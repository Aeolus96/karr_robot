#!/usr/bin/env python3
"""RobStride 02 setup over CAN only (no Windows GUI). Private protocol, host id 0xFD, 1 Mbit/s.

  robstride_tool.py --id 11 info                                  # default: SocketCAN can_karr
  robstride_tool.py --bus slcan --channel /dev/ttyACM0 --id 11 info  # CANable2 on slcan firmware

Commands (only `jog` moves the motor; everything else leaves it disabled):
  info                 ping + key parameters (mode, faults, position, bus voltage, limits)
  watch                print position at 10 Hz while disabled: turn the output by hand to check sign and range
  read NAME|0xIDX      read one parameter
  write NAME VALUE     write one parameter to RAM (lost at power-off unless you `save`)
  zero                 make the current position the mechanical zero (motor disabled)
  save                 store RAM parameters to flash
  findstop +1|-1     creep (0.15 rad/s, --stop-kp) until the wheel stalls on the end stop, print the angle, go back
  jog TARGET_RAD       MIT-mode move to TARGET (actuator rad) at --speed rad/s with --kp/--kd, then hold --hold s
  stop                 disable (and clear faults with --clear)
  powertest            guided test: does the position survive a power cycle, and after turning the shaft while off?
  center               steering centring for one or more motors (--id 14 --id 11): live angles while disabled,
                       line the wheels up straight by hand, Enter sets the zero on all of them

Stop ROS (ros2_control) first: only one program should talk to a motor at a time.
"""
import argparse
import math
import struct
import sys
import time

import can

HOST = 0xFD
P_MAX, V_MAX, T_MAX, KP_MAX, KD_MAX = 4 * math.pi, 44.0, 17.0, 500.0, 5.0  # RS02
FAULTS = ['undervoltage', 'overcurrent', 'overtemp', 'encoder', 'hall', 'uncalibrated']
MODES = {0: 'reset (disabled)', 1: 'calibration', 2: 'run (enabled)'}
# name: (index, type). 'f' float32, 'B' uint8, 'I' uint32
PARAMS = {
    'run_mode': (0x7005, 'B'),      # 0 MIT/operation, 1 PP position, 2 speed, 3 current, 5 CSP position (fw dependent)
    'iq_ref': (0x7006, 'f'),
    'spd_ref': (0x700A, 'f'),
    'limit_torque': (0x700B, 'f'),  # Nm
    'cur_kp': (0x7010, 'f'),
    'cur_ki': (0x7011, 'f'),
    'loc_ref': (0x7016, 'f'),       # rad, position target in position modes
    'limit_spd': (0x7017, 'f'),     # rad/s, CSP speed limit
    'limit_cur': (0x7018, 'f'),     # A
    'mech_pos': (0x7019, 'f'),      # rad, output side
    'iqf': (0x701A, 'f'),
    'mech_vel': (0x701B, 'f'),
    'vbus': (0x701C, 'f'),
    'loc_kp': (0x701E, 'f'),
    'spd_kp': (0x701F, 'f'),
    'spd_ki': (0x7020, 'f'),
    'can_timeout': (0x7028, 'I'),   # 20 kHz ticks, 20000 = 1 s, 0 = off
}


def u16(x, lo, hi):
    x = min(max(x, lo), hi)
    return int((x - lo) * 65535.0 / (hi - lo) + 0.5)


def f16(u, lo, hi):
    return lo + (hi - lo) * u / 65535.0


class Motor:
    def __init__(self, bus, motor_id):
        self.bus, self.id = bus, motor_id

    def _send(self, typ, data=b'\x00' * 8, area2=HOST):
        try:
            self.bus.send(can.Message(arbitration_id=(typ << 24) | (area2 << 8) | self.id, data=data,
                                      is_extended_id=True), timeout=0.05)
            return True
        except can.CanError:
            # Nobody on the bus to ACK (motor power off): the TX queue fills up (ENOBUFS). Treat as no reply.
            time.sleep(0.2)
            return False

    def _wait(self, typ, timeout=0.3):
        end = time.time() + timeout
        while time.time() < end:
            m = self.bus.recv(0.02)
            if m is None or not m.is_extended_id:
                continue
            aid = m.arbitration_id
            if aid >> 24 == typ and ((aid >> 8) & 0xFF) == self.id:
                return m
            if aid >> 24 == 21 and ((aid >> 8) & 0xFF) == self.id:
                print(f'  fault frame: {bytes(m.data).hex()}')
        return None

    def feedback(self, typ, data=b'\x00' * 8, area2=HOST):
        if not self._send(typ, data, area2):
            return None
        m = self._wait(2)
        if m is None:
            return None
        aid = m.arbitration_id
        p, v, t, temp = struct.unpack('>HHHH', m.data)
        raw = f16(p, -P_MAX, P_MAX)
        # Output encoder is absolute over one turn only (power-up reads [0, 2pi)); show it in [-pi, pi) like
        # the ros2_control driver does. 'raw' is what the motor reports and what MIT commands are relative to.
        return dict(raw=raw, pos=raw - 2 * math.pi * math.floor((raw + math.pi) / (2 * math.pi)), vel=f16(v, -V_MAX, V_MAX), torque=f16(t, -T_MAX, T_MAX),
                    temp=temp / 10.0, fault=(aid >> 16) & 0x3F, mode=(aid >> 22) & 0x3)

    def ping(self):
        return self.feedback(4, bytes(8))  # stop frame: harmless, always answered with feedback

    def stop(self, clear=False):
        return self.feedback(4, bytes([1 if clear else 0]) + bytes(7))

    def enable(self):
        return self.feedback(3)

    def read(self, name):
        idx, fmt = PARAMS[name] if name in PARAMS else (int(name, 0), 'f')
        self._send(17, struct.pack('<HH', idx, 0) + bytes(4))
        m = self._wait(17)
        if m is None:
            return None
        raw = bytes(m.data[4:8])
        return raw[0] if fmt == 'B' else struct.unpack('<' + fmt, raw)[0]

    def write(self, name, value):
        idx, fmt = PARAMS[name] if name in PARAMS else (int(name, 0), 'f')
        val = struct.pack('<B', int(value)) + bytes(3) if fmt == 'B' else struct.pack('<' + fmt, type(1 if fmt == 'I' else 1.0)(value))
        return self.feedback(18, struct.pack('<HH', idx, 0) + val)

    def zero(self):
        return self.feedback(6, bytes([1]) + bytes(7))

    def save(self):
        return self.feedback(22, bytes(range(1, 9)))

    def mit(self, pos, vel, kp, kd, torque=0.0):
        data = struct.pack('>HHHH', u16(pos, -P_MAX, P_MAX), u16(vel, -V_MAX, V_MAX), u16(kp, 0, KP_MAX), u16(kd, 0, KD_MAX))
        return self.feedback(1, data, area2=u16(torque, -T_MAX, T_MAX))


def show(fb):
    if fb is None:
        print('  no reply')
        return
    faults = [n for i, n in enumerate(FAULTS) if fb['fault'] >> i & 1] or ['none']
    print(f"  pos {fb['pos']:+.4f} rad ({math.degrees(fb['pos']):+.2f} deg)  vel {fb['vel']:+.3f} rad/s  "
          f"torque {fb['torque']:+.2f} Nm  temp {fb['temp']:.1f} C  mode {MODES.get(fb['mode'], fb['mode'])}  "
          f"faults {', '.join(faults)}")


def center(bus, ids):
    """Live angles of all motors (disabled); Enter zeroes them all at the current position."""
    import select
    motors = [Motor(bus, i) for i in ids]
    for mm in motors:
        if mm.stop() is None:
            sys.exit(f'No reply from id {mm.id}')
    print('Motors disabled. Turn each wheel straight ahead by hand (straightedge across the tyres helps).')
    print('Enter = set zero on all, q + Enter = cancel.')
    while True:
        line = '  '.join(f'id {mm.id}: {math.degrees(fb["pos"]):+7.2f} deg' if (fb := mm.ping()) else f'id {mm.id}: ---'
                         for mm in motors)
        print('\r  ' + line + '   ', end='', flush=True)
        if select.select([sys.stdin], [], [], 0.1)[0]:
            if sys.stdin.readline().strip().lower().startswith('q'):
                print('\ncancelled, nothing changed')
                return
            break
    print()
    for mm in motors:
        before = mm.ping()
        mm.zero()
        time.sleep(0.05)
        after = mm.ping()
        print(f'  id {mm.id}: {math.degrees(before["pos"]):+.2f} deg -> {math.degrees(after["pos"]):+.2f} deg')
    print('Zero set. Check: power-cycle the motors later and run `info`: mech_pos should still read ~0 here.')


GEAR_RS02 = 7.75  # internal planetary: one rotor turn = 360/7.75 = 46.45 deg at the output


def powertest(bus, ids):
    """Find out what the encoder remembers across power cycles. Motors stay disabled throughout."""
    motors = [Motor(bus, i) for i in ids]
    steps = [('Power-cycle WITHOUT touching the shafts.', 0),
             ('Power off, turn each output shaft about +20 deg (left), power on.', 20),
             ('Power off, turn each output shaft about +90 deg from the previous spot, power on.', 90),
             ('Power off, turn each output shaft one full turn (+360 deg), power on.', 360)]

    def read_all(wait=False):
        out = {}
        for mm in motors:
            fb = None
            for _ in range(100 if wait else 1):   # up to ~30 s for the motor to boot after power-on
                fb = mm.ping()
                if fb:
                    break
                time.sleep(0.2)
            out[mm.id] = math.degrees(fb['raw']) if fb else None
        return out

    def live_until_enter(prompt):
        import select
        print(prompt)
        while True:
            r = read_all()
            print('\r  ' + '  '.join(f'id {i}: ' + (f'{v:+8.2f} deg' if v is not None else '  (off) ') for i, v in r.items())
                  + '   ', end='', flush=True)
            if select.select([sys.stdin], [], [], 0.15)[0]:
                sys.stdin.readline()
                print()
                return

    for mm in motors:
        mm.stop()
    print(f'Motors stay disabled. Mark each output hub with tape so you can judge angles by eye.')
    print(f'One rotor turn = {360 / GEAR_RS02:.2f} deg at the output: a jump of a multiple of that means only the')
    print('motor-side encoder (single turn) is remembered.\n')
    results = []
    for text, moved in steps:
        before = read_all(wait=True)
        now = '  '.join(f'id {i}: {v:+.2f} deg' if v is not None else f'id {i}: ---' for i, v in before.items())
        live_until_enter(f'Start: {now}\n{text}\nPress Enter when it is powered on again and the readings are back.')
        after = read_all(wait=True)
        for i in ids:
            if before[i] is None or after[i] is None:
                print(f'  id {i}: no reading')
                continue
            d = after[i] - before[i]
            k = (d - moved) / (360 / GEAR_RS02)
            results.append((text, i, moved, d))
            print(f'  id {i}: moved ~{moved:+.0f} deg by hand, reading changed {d:+.2f} deg'
                  f'  (error {d - moved:+.1f} deg = {k:+.2f} rotor turns)')
        print()
    print('Summary (paste this back):')
    for text, i, moved, d in results:
        print(f'  id {i}  hand {moved:+4.0f}  reading {d:+8.2f}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bus', default='socketcan', choices=['socketcan', 'slcan'])
    ap.add_argument('--channel', default='can_karr')
    ap.add_argument('--id', type=int, action='append', required=True, help='repeat for several motors (center)')
    ap.add_argument('--speed', type=float, default=0.5, help='jog: rad/s (actuator side)')
    ap.add_argument('--kp', type=float, default=20.0, help='jog: Nm/rad')
    ap.add_argument('--kd', type=float, default=1.0, help='jog: Nm s/rad')
    ap.add_argument('--hold', type=float, default=1.0, help='jog: seconds to hold at the target before disabling')
    ap.add_argument('--limit', type=float, default=math.radians(170), help='jog: refuse targets beyond +-this (rad)')
    ap.add_argument('--stop-kp', type=float, default=10.0, help='findstop: spring, Nm/rad (stall = 3 deg behind)')
    ap.add_argument('--back', action='store_true', help='jog: after the hold, return to the start position')
    ap.add_argument('--log', help='jog: write t,target,pos,vel,torque CSV here (100 Hz)')
    ap.add_argument('--clear', action='store_true', help='stop: also clear faults')
    ap.add_argument('cmd', choices=['info', 'watch', 'read', 'write', 'zero', 'save', 'jog', 'stop', 'center', 'powertest', 'findstop'])
    ap.add_argument('args', nargs='*')
    a = ap.parse_args()

    if a.cmd not in ('center', 'powertest') and len(a.id) != 1:
        sys.exit(f'{a.cmd} takes exactly one --id')
    bus = can.Bus(interface=a.bus, channel=a.channel, bitrate=1000000) if a.bus == 'slcan' else \
        can.Bus(interface='socketcan', channel=a.channel)
    m = Motor(bus, a.id[0])
    try:
        if a.cmd == 'center':
            center(bus, a.id)
        elif a.cmd == 'powertest':
            powertest(bus, a.id)
        elif a.cmd == 'info':
            show(m.ping())
            for n in ['run_mode', 'mech_pos', 'vbus', 'limit_torque', 'limit_cur', 'limit_spd', 'loc_kp', 'can_timeout']:
                v = m.read(n)
                print(f'  {n:13s} {v if v is not None else "no reply"}')
        elif a.cmd == 'watch':
            print('Ctrl-C to stop. Motor stays disabled; turn the output by hand.')
            while True:
                fb = m.ping()
                if fb:
                    print(f"\r  {fb['pos']:+.4f} rad  {math.degrees(fb['pos']):+8.2f} deg   ", end='', flush=True)
                time.sleep(0.1)
        elif a.cmd == 'read':
            print(f'  {a.args[0]} = {m.read(a.args[0])}')
        elif a.cmd == 'write':
            show(m.write(a.args[0], float(a.args[1])))
            print(f'  readback {a.args[0]} = {m.read(a.args[0])}  (RAM only until `save`)')
        elif a.cmd == 'zero':
            fb = m.ping()
            if fb and fb['mode'] == 2:
                sys.exit('Motor is enabled. Run `stop` first.')
            print('before:'), show(fb)
            m.zero()
            time.sleep(0.1)
            print('after:'), show(m.ping())
        elif a.cmd == 'save':
            show(m.save())
            print('  saved to flash')
        elif a.cmd == 'stop':
            show(m.stop(a.clear))
        elif a.cmd == 'findstop':
            # Soft search for the mechanical end stop: the target creeps outwards with a weak spring (kp 10 Nm/rad),
            # so the wheel touches the stop with < 1 Nm extra. Stall = the wheel trails the target by > 3 deg.
            sign = 1.0 if float(a.args[0]) > 0 else -1.0
            fb = m.stop(clear=True)
            if fb is None:
                sys.exit('No reply')
            m.write('run_mode', 0)
            m.write('can_timeout', 20000 * 0.5)
            pos, k = fb['pos'], fb['raw'] - fb['pos']
            start, tgt = pos, pos
            kp, kd, speed, dt = a.stop_kp, 1.0, 0.15, 0.01
            show(m.enable())
            hit = None
            try:
                while abs(tgt) < math.radians(175):
                    tgt += sign * speed * dt
                    fb = m.mit(tgt + k, sign * speed, kp, kd)
                    if fb and fb['fault']:
                        show(fb)
                        break
                    if fb and sign * (tgt - (fb['raw'] - k)) > math.radians(3):
                        hit = fb['raw'] - k
                        break
                    time.sleep(dt)
                if hit is None:
                    print(f'  no stop found up to {math.degrees(tgt):+.1f} deg')
                else:
                    time.sleep(0.3)   # let it settle against the stop, hold the weak spring
                    fb = m.mit(tgt + k, 0.0, kp, kd)
                    print(f'  END STOP {"left (+)" if sign > 0 else "right (-)"}: touched at {math.degrees(hit):+.2f} deg, '
                          f'resting at {math.degrees(fb["raw"] - k):+.2f} deg, {fb["torque"]:+.2f} Nm')
                # back to where it started, same weak spring
                pos = fb['raw'] - k if fb else tgt
                while abs(start - pos) > 1e-4:
                    pos += max(-0.5 * dt, min(0.5 * dt, start - pos))
                    m.mit(pos + k, 0.0, 150.0, 5.0)   # firm return: a weak spring stalled on FL
                    time.sleep(dt)
                time.sleep(0.5)
            finally:
                print('final:'), show(m.stop())
        elif a.cmd == 'jog':
            target = float(a.args[0])
            if abs(target) > a.limit:
                sys.exit(f'Target {target:.3f} rad is beyond --limit {a.limit:.3f} rad')
            fb = m.stop(clear=True)
            if fb is None:
                sys.exit('No reply')
            m.write('run_mode', 0)
            m.write('can_timeout', 20000 * 0.5)  # motor stops by itself 0.5 s after this script dies
            pos, k = fb['pos'], fb['raw'] - fb['pos']   # work in [-pi, pi), command in the motor's raw frame
            if abs(pos) > a.limit:
                sys.exit(f'Motor is at {math.degrees(pos):+.1f} deg, beyond --limit: run `center` first')
            fb = m.enable()
            show(fb)
            dt, t_end = 0.01, None
            goals = [target, pos] if a.back else [target]
            log = open(a.log, 'w') if a.log else None
            if log:
                log.write('t,target,pos,vel,torque\n')
            t0, next_t = time.time(), time.time()
            try:
                while goals:
                    goal = goals[0]
                    step = max(-a.speed * dt, min(a.speed * dt, goal - pos))
                    pos += step
                    fb = m.mit(pos + k, step / dt, a.kp, a.kd)
                    if fb and fb['fault']:
                        show(fb)
                        break
                    if log and fb:
                        log.write(f"{time.time() - t0:.4f},{pos:.5f},{fb['raw'] - k:.5f},{fb['vel']:.4f},{fb['torque']:.3f}\n")
                    if abs(goal - pos) < 1e-6:
                        t_end = t_end or time.time() + a.hold
                        if time.time() > t_end:
                            goals.pop(0)
                            t_end = None
                    next_t += dt
                    time.sleep(max(0.0, next_t - time.time()))   # steady 100 Hz, not 100 Hz + loop time
            finally:
                print('final:'), show(m.stop())
                if log:
                    log.close()
    except KeyboardInterrupt:
        pass
    finally:
        if a.cmd in ('jog', 'findstop'):
            m.stop()
        bus.shutdown()


if __name__ == '__main__':
    main()
