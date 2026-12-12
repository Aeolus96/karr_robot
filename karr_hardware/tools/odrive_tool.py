#!/usr/bin/env python3
"""ODrive S1 setup over CAN (CANSimple + endpoint access), replaces the USB/odrivetool scripts.

  odrive_tool.py --node 1 status                  # state, errors, bus voltage, hall state, key config (read-only)
  odrive_tool.py --node 1 dump [prefix ...]       # read endpoints whose path starts with a prefix (read-only)
  odrive_tool.py --node 1 apply odrive_s1.json    # write config, read it back, show changes (RAM only)
  odrive_tool.py --node 1 apply odrive_s1.json --save   # ... then save_configuration (ODrive reboots)
  odrive_tool.py --node 1 calibrate motor|hall|full [--save]  # DRAWS CURRENT / MOVES THE WHEEL
  odrive_tool.py --node 1 spin 0.2 [--time 3]     # closed loop velocity, turns/s, then idle. MOVES THE WHEEL
  odrive_tool.py --node 1 set axis0.controller.config.vel_gain 1.0   # write one value (RAM), read it back
  odrive_tool.py --node 1 idle                    # request IDLE
  odrive_tool.py --node 1 clear                   # clear errors

Endpoint ids come from flat_endpoints.json for the exact firmware/hardware (downloaded once into ~/.cache/odrive
from ODrive's release index; the tool checks the device's Get_Version against it). Values are little-endian.
Stop the ROS stack first: two programs commanding the same ODrive fight each other.
"""
import argparse
import json
import math
import os
import struct
import sys
import time
import urllib.request

import can

# CANSimple command ids (fw 0.6.x)
GET_VERSION, HEARTBEAT, ESTOP, GET_ERROR, RXSDO, TXSDO = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05
SET_AXIS_STATE, ENCODER_EST, SET_CONTROLLER_MODE, SET_INPUT_VEL = 0x07, 0x09, 0x0B, 0x0D
CLEAR_ERRORS, BUS_VI = 0x18, 0x17
STATE = {0: 'UNDEFINED', 1: 'IDLE', 2: 'STARTUP_SEQUENCE', 3: 'FULL_CALIBRATION_SEQUENCE', 4: 'MOTOR_CALIBRATION',
         6: 'ENCODER_INDEX_SEARCH', 7: 'ENCODER_OFFSET_CALIBRATION', 8: 'CLOSED_LOOP_CONTROL', 9: 'LOCKIN_SPIN',
         10: 'ENCODER_DIR_FIND', 11: 'HOMING', 12: 'ENCODER_HALL_POLARITY_CALIBRATION',
         13: 'ENCODER_HALL_PHASE_CALIBRATION', 14: 'ANTICOGGING_CALIBRATION'}
CALIB = {'motor': 4, 'hall_polarity': 12, 'hall_phase': 13, 'offset': 7, 'full': 3}
ERRORS = {0x1: 'INITIALIZING', 0x2: 'SYSTEM_LEVEL', 0x4: 'TIMING_ERROR', 0x8: 'MISSING_ESTIMATE',
          0x10: 'BAD_CONFIG', 0x20: 'DRV_FAULT', 0x40: 'MISSING_INPUT', 0x100: 'DC_BUS_OVER_VOLTAGE',
          0x200: 'DC_BUS_UNDER_VOLTAGE', 0x400: 'DC_BUS_OVER_CURRENT', 0x800: 'DC_BUS_OVER_REGEN_CURRENT',
          0x1000: 'CURRENT_LIMIT_VIOLATION', 0x2000: 'MOTOR_OVER_TEMP', 0x4000: 'INVERTER_OVER_TEMP',
          0x8000: 'VELOCITY_LIMIT_VIOLATION', 0x10000: 'POSITION_LIMIT_VIOLATION', 0x1000000: 'WATCHDOG_TIMER_EXPIRED',
          0x2000000: 'ESTOP_REQUESTED', 0x4000000: 'SPINOUT_DETECTED', 0x8000000: 'BRAKE_RESISTOR_DISARMED',
          0x10000000: 'THERMISTOR_DISCONNECTED', 0x40000000: 'CALIBRATION_ERROR'}
RESULT = {0: 'SUCCESS', 1: 'BUSY', 2: 'CANCELLED', 3: 'DISARMED', 4: 'NO_RESPONSE', 5: 'POLE_PAIR_CPR_MISMATCH',
          6: 'PHASE_RESISTANCE_OUT_OF_RANGE', 7: 'PHASE_INDUCTANCE_OUT_OF_RANGE', 8: 'UNBALANCED_PHASES',
          9: 'INVALID_MOTOR_TYPE', 10: 'ILLEGAL_HALL_STATE', 11: 'TIMEOUT', 12: 'HOMING_WITHOUT_ENDSTOP',
          13: 'INVALID_STATE', 14: 'NOT_CALIBRATED', 15: 'NOT_CONVERGING',
          16: '16 (seen when calibration_current > current_soft_max)'}
FMT = {'bool': '?', 'uint8': 'B', 'int8': 'b', 'uint16': 'H', 'int16': 'h', 'uint32': 'I', 'int32': 'i',
       'uint64': 'Q', 'int64': 'q', 'float': 'f'}
INDEX_URL = 'https://api.odriverobotics.com/releases/firmware/index'

STATUS_PATHS = [
    'vbus_voltage', 'ibus', 'axis0.active_errors', 'axis0.disarm_reason', 'axis0.procedure_result',
    'hall_encoder0.raw_hall_state', 'axis0.motor.motor_thermistor.config.enabled',
    'config.dc_bus_overvoltage_trip_level', 'config.dc_bus_undervoltage_trip_level',
    'config.dc_max_positive_current', 'config.dc_max_negative_current',
    'config.brake_resistor0.enable', 'config.brake_resistor0.resistance',
    'axis0.config.motor.motor_type', 'axis0.config.motor.pole_pairs', 'axis0.config.motor.torque_constant',
    'axis0.config.motor.phase_resistance', 'axis0.config.motor.phase_resistance_valid',
    'axis0.config.motor.phase_inductance', 'axis0.config.motor.phase_inductance_valid',
    'axis0.config.motor.current_soft_max', 'axis0.config.motor.current_hard_max',
    'hall_encoder0.config.enabled', 'hall_encoder0.config.hall_polarity_calibrated',
    'hall_encoder0.config.edges_calibrated', 'axis0.config.commutation_encoder', 'axis0.config.load_encoder',
    'axis0.commutation_mapper.config.offset_valid',
    'axis0.config.enable_watchdog', 'axis0.config.watchdog_timeout',
    'axis0.controller.config.control_mode', 'axis0.controller.config.input_mode',
    'axis0.controller.config.vel_limit', 'axis0.controller.config.vel_gain',
    'axis0.controller.config.vel_integrator_gain',
    'axis0.config.can.encoder_msg_rate_ms', 'axis0.config.can.heartbeat_msg_rate_ms', 'can.config.baud_rate',
]


def decode_bits(v, table):
    return '|'.join(n for b, n in table.items() if v & b) or ('none' if v == 0 else hex(v))


class ODrive:
    def __init__(self, bus, node):
        self.bus, self.node = bus, node
        self.ep = None

    def _id(self, cmd):
        return self.node << 5 | cmd

    def send(self, cmd, data=b'', rtr=False):
        self.bus.send(can.Message(arbitration_id=self._id(cmd), data=data, is_extended_id=False,
                                  is_remote_frame=rtr, dlc=8 if rtr else len(data)))

    def recv(self, cmd, timeout=0.5, match=None):
        end = time.time() + timeout
        while time.time() < end:
            m = self.bus.recv(0.05)
            if m and not m.is_extended_id and not m.is_remote_frame and m.arbitration_id == self._id(cmd):
                if match is None or match(m):
                    return m
        return None

    def heartbeat(self, timeout=0.5):
        m = self.recv(HEARTBEAT, timeout)
        if m is None:
            return None
        err, state, result, traj = struct.unpack('<IBBB', bytes(m.data[:7]))
        return dict(error=err, state=state, result=result)

    def version(self):
        self.send(GET_VERSION, rtr=True)
        m = self.recv(GET_VERSION)
        if m is None:
            return None
        d = m.data
        return f'{d[1]}.{d[2]}.{d[3]}', f'{d[4]}.{d[5]}.{d[6]}'

    def load_endpoints(self):
        v = self.version()
        if v is None:
            sys.exit(f'ODrive node {self.node}: no reply to Get_Version (powered? right node id?)')
        hw, fw = v
        path = os.path.expanduser(f'~/.cache/odrive/flat_endpoints_{hw}_{fw}.json')
        if not os.path.isfile(path):
            download_endpoints(hw, fw, path)
        self.ep = json.load(open(path))
        assert self.ep['fw_version'].partition('-')[0] == fw and self.ep['hw_version'] == hw, 'endpoint file mismatch'
        return hw, fw

    def _ep(self, path):
        if path not in self.ep['endpoints']:
            raise KeyError(f'unknown endpoint {path}')
        e = self.ep['endpoints'][path]
        return e['id'], e['type']

    def read(self, path):
        eid, typ = self._ep(path)
        size = struct.calcsize('<' + FMT[typ])
        self.send(RXSDO, struct.pack('<BHB', 0, eid, 0))
        # a write confirmation for the same endpoint has no value bytes: skip it
        m = self.recv(TXSDO, match=lambda m: len(m.data) >= 4 + size and
                      struct.unpack('<H', bytes(m.data[1:3]))[0] == eid)
        if m is None:
            return None
        return struct.unpack('<' + FMT[typ], bytes(m.data[4:4 + size]))[0]

    def write(self, path, value):
        eid, typ = self._ep(path)
        if typ == 'bool':
            value = bool(value)
        elif typ != 'float':
            value = int(value)
        self.send(RXSDO, struct.pack('<BHB' + FMT[typ], 1, eid, 0, value))
        # fw >= 0.6.11 confirms a write with an empty TxSdo for the endpoint
        return self.recv(TXSDO, 0.2, match=lambda m: len(m.data) == 4 and
                         struct.unpack('<H', bytes(m.data[1:3]))[0] == eid) is not None

    def call(self, path):
        eid, _ = self._ep(path)
        self.send(RXSDO, struct.pack('<BHB', 1, eid, 0))

    def set_state(self, s):
        self.send(SET_AXIS_STATE, struct.pack('<I', s))


def download_endpoints(hw, fw, path):
    print(f'Downloading flat_endpoints.json for hw {hw} fw {fw} ...')
    with urllib.request.urlopen(INDEX_URL, timeout=20) as r:
        idx = json.load(r)
    files = {f['content']: f for f in idx['files']}
    board = [int(x) for x in hw.split('.')]
    for c in idx['commits']:
        if c.get('commit_hash') == fw and c.get('board') == board and c.get('app') == 'default':
            url = files[c['content']]['url'].rsplit('/', 1)[0] + '/flat_endpoints.json'
            os.makedirs(os.path.dirname(path), exist_ok=True)
            urllib.request.urlretrieve(url, path)
            return
    sys.exit(f'No release found for hw {hw} fw {fw}')


def fmt(v):
    if isinstance(v, float):
        return f'{v:.6g}'
    return str(v)


def show_hb(od):
    hb = od.heartbeat(0.3)
    if hb:
        print(f'  state {STATE.get(hb["state"], hb["state"])}, errors {decode_bits(hb["error"], ERRORS)}, '
              f'last procedure {RESULT.get(hb["result"], hb["result"])}')
    else:
        print('  no heartbeat')
    return hb


def wait_idle(od, timeout):
    """Follow a calibration in the heartbeat until the axis is back in IDLE. Ctrl+C aborts to IDLE."""
    t0 = time.time()
    seen_busy = False
    try:
        while time.time() - t0 < timeout:
            od.call('axis0.watchdog_feed')   # 0.2 s watchdog would otherwise abort the procedure
            hb = od.heartbeat(0.1)
            if hb is None:
                continue
            print(f'\r  {time.time() - t0:5.1f} s  {STATE.get(hb["state"], hb["state"]):<36}'
                  f'errors {decode_bits(hb["error"], ERRORS)}   ', end='', flush=True)
            if hb['state'] != 1:
                seen_busy = True
            elif seen_busy or time.time() - t0 > 2:
                print()
                return hb
    except KeyboardInterrupt:
        od.set_state(1)
        print('\n  aborted: IDLE requested')
        return None
    od.set_state(1)
    print('\n  timeout: IDLE requested')
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--channel', default='can_karr')
    ap.add_argument('--node', type=int, required=True)
    ap.add_argument('--save', action='store_true', help='save_configuration afterwards (ODrive reboots)')
    ap.add_argument('--time', type=float, default=3.0, help='spin duration, s')
    ap.add_argument('--log', help='spin: write t,pos,vel,iq_set,iq_meas CSV here')
    ap.add_argument('--torque-ff', type=float, default=0.0,
                    help='spin: friction feed-forward, Nm, added in the direction of the command')
    ap.add_argument('cmd', choices=['status', 'dump', 'apply', 'set', 'calibrate', 'spin', 'idle', 'clear'])
    ap.add_argument('args', nargs='*')
    a = ap.parse_args()

    bus = can.Bus(interface='socketcan', channel=a.channel)
    od = ODrive(bus, a.node)
    try:
        if a.cmd == 'idle':
            od.set_state(1)
            show_hb(od)
            return
        if a.cmd == 'clear':
            od.send(CLEAR_ERRORS, bytes([0]))
            time.sleep(0.2)
            show_hb(od)
            return
        hw, fw = od.load_endpoints()
        print(f'ODrive node {a.node}: hw {hw}, fw {fw}')
        if a.cmd == 'status':
            show_hb(od)
            for p in STATUS_PATHS:
                try:
                    v = od.read(p)
                except KeyError:
                    continue
                if p == 'axis0.active_errors' and v is not None:
                    v = f'{v:#x} {decode_bits(v, ERRORS)}'
                if p == 'axis0.disarm_reason' and v is not None:
                    v = f'{v:#x} {decode_bits(v, ERRORS)}'
                print(f'  {p:<48} {fmt(v)}')
        elif a.cmd == 'dump':
            prefixes = a.args or ['config.', 'axis0.config.', 'axis0.controller.config.', 'hall_encoder0.config.']
            for p, e in od.ep['endpoints'].items():
                if e['type'] in FMT and any(p.startswith(x) for x in prefixes):
                    print(f'  {p:<60} {fmt(od.read(p))}')
        elif a.cmd == 'set':
            if len(a.args) % 2:
                sys.exit('set: path value [path value ...]')
            for k, v in zip(a.args[::2], a.args[1::2]):
                old = od.read(k)
                v = {'true': True, 'false': False}.get(v.lower(), v)
                od.write(k, float(v) if not isinstance(v, bool) else v)
                print(f'  {k:<56} {fmt(old):>12} -> {fmt(od.read(k))}  (RAM)')
        elif a.cmd == 'apply':
            if not a.args:
                sys.exit('apply needs a config json')
            cfg = {k: v for k, v in json.load(open(a.args[0])).items() if not k.startswith('_')}
            hb = od.heartbeat()
            if hb and hb['state'] != 1:
                sys.exit('Axis is not IDLE: refusing to change config')
            for k, v in cfg.items():
                old = od.read(k)
                od.write(k, v)
                new = od.read(k)
                ok = new is not None and (abs(new - v) < 1e-4 * max(1, abs(v)) if isinstance(new, float) and
                                          math.isfinite(v) else new == v)
                mark = ' ' if old == new else '*'
                print(f' {mark} {k:<56} {fmt(old):>12} -> {fmt(new):<12}{"" if ok else "  !! not accepted"}')
            if a.save:
                print('save_configuration (ODrive reboots) ...')
                od.call('save_configuration')
                time.sleep(3)
                show_hb(od)
            else:
                print('Not saved (RAM only). Re-run with --save to store it.')
        elif a.cmd == 'calibrate':
            which = (a.args or ['full'])[0]
            if which not in CALIB:
                sys.exit(f'calibrate: one of {", ".join(CALIB)}')
            od.send(CLEAR_ERRORS, bytes([0]))
            time.sleep(0.1)
            print(f'Requesting {STATE[CALIB[which]]}. Ctrl+C aborts (IDLE).')
            # The ODrive refuses motor calibration (procedure result 16) if calibration_current is above
            # current_soft_max: lift the soft limit for the procedure only, in RAM, and put it back afterwards.
            soft = od.read('axis0.config.motor.current_soft_max')
            cal = max(od.read('axis0.config.motor.calibration_current'), od.read('axis0.config.calibration_lockin.current'))
            if soft is not None and cal is not None and cal > soft:
                od.write('axis0.config.motor.current_soft_max', cal + 2.0)
            od.call('axis0.watchdog_feed')
            od.set_state(CALIB[which])
            try:
                hb = wait_idle(od, 60)
            finally:
                if soft is not None and cal is not None and cal > soft:
                    od.write('axis0.config.motor.current_soft_max', soft)
            show_hb(od)
            for p in ['axis0.config.motor.phase_resistance', 'axis0.config.motor.phase_inductance',
                      'hall_encoder0.config.hall_polarity', 'hall_encoder0.config.hall_polarity_calibrated',
                      'axis0.commutation_mapper.config.offset', 'axis0.commutation_mapper.config.offset_valid']:
                try:
                    print(f'  {p:<48} {fmt(od.read(p))}')
                except KeyError:
                    pass
            if a.save and hb and hb['result'] == 0 and hb['error'] == 0:
                print('save_configuration (ODrive reboots) ...')
                od.call('save_configuration')
                time.sleep(3)
                show_hb(od)
            elif a.save:
                print('Not saved: calibration did not finish cleanly.')
        elif a.cmd == 'spin':
            vel = float(a.args[0])
            if abs(vel) > 1.5:
                sys.exit('spin: keep |vel| <= 1.5 turns/s (~2.6 mph) for bench tests')
            od.send(CLEAR_ERRORS, bytes([0]))
            od.send(SET_CONTROLLER_MODE, struct.pack('<II', 2, 1))   # velocity, passthrough
            od.send(SET_INPUT_VEL, struct.pack('<ff', 0.0, 0.0))
            od.set_state(8)
            t0 = time.time()
            samples = []
            try:
                log = open(a.log, 'w') if a.log else None
                if log:
                    log.write('t,pos_turns,vel_turns_s,iq_set_A,iq_meas_A\n')
                iq = (float('nan'), float('nan'))
                next_cmd = 0.0
                while time.time() - t0 < a.time:
                    now = time.time()
                    if now >= next_cmd:   # 50 Hz command + watchdog feed
                        od.send(SET_INPUT_VEL, struct.pack('<ff', vel, a.torque_ff if vel >= 0 else -a.torque_ff))
                        od.call('axis0.watchdog_feed')
                        next_cmd = now + 0.02
                    m = od.bus.recv(0.005)
                    if m is None or m.is_extended_id or m.is_remote_frame or m.arbitration_id >> 5 != od.node:
                        continue
                    cmd = m.arbitration_id & 0x1F
                    if cmd == 0x14 and len(m.data) == 8:          # Get_Iq: setpoint, measured
                        iq = struct.unpack('<ff', bytes(m.data))
                    elif cmd == HEARTBEAT:
                        err = struct.unpack('<I', bytes(m.data[:4]))[0]
                        if err & ~0x1 and now - t0 > 0.3:   # first heartbeats can still carry pre-clear flags
                            print(f'\n  error: {decode_bits(err, ERRORS)}')
                            break
                    elif cmd == ENCODER_EST:
                        pos, v = struct.unpack('<ff', bytes(m.data))
                        samples.append((pos, v))
                        if abs(v) > max(2 * abs(vel), abs(vel) + 0.5):   # runaway / oscillation guard
                            print(f'\n  aborted: speed {v:+.2f} turns/s far above the {vel:+.2f} command')
                            break
                        if log:
                            log.write(f'{now - t0:.3f},{pos:.4f},{v:.4f},{iq[0]:.3f},{iq[1]:.3f}\n')
                        print(f'\r  pos {pos:+9.3f} turns  vel {v:+7.3f} turns/s  Iq {iq[1]:+6.2f} A   ',
                              end='', flush=True)
                if log:
                    log.close()
            finally:
                for _ in range(15):   # ramp-down window, keep feeding the watchdog
                    od.send(SET_INPUT_VEL, struct.pack('<ff', 0.0, 0.0))
                    od.call('axis0.watchdog_feed')
                    time.sleep(0.02)
                od.set_state(1)
                od.recv(HEARTBEAT, 0.5, match=lambda m: m.data[4] == 1)   # wait for a post-IDLE heartbeat
                if samples:
                    import statistics
                    vs = [v for _, v in samples[len(samples) // 3:]]
                    print(f'\n  steady part: mean {statistics.mean(vs):+.3f} turns/s, '
                          f'min {min(vs):+.3f}, max {max(vs):+.3f}, moved {samples[-1][0] - samples[0][0]:+.3f} turns')
                print()
                show_hb(od)
    finally:
        bus.shutdown()


if __name__ == '__main__':
    main()
