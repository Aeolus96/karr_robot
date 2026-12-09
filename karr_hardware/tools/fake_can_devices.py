#!/usr/bin/env python3
"""Fake K.A.R.R. CAN devices on a virtual bus, to test karr_hardware without the robot.

Emulates 4 ODrive S1 (CANSimple, nodes 1-4) and 2 RobStride 02 (private protocol, ids 11 and 14) closely enough
for the hardware components: heartbeats, encoder estimates, axis state changes, enable/stop/MIT replies.

  sudo modprobe vcan && sudo ip link add can_karr type vcan && sudo ip link set can_karr up
  python3 fake_can_devices.py --interface can_karr
  ros2 launch karr_bringup robot.launch.py

Needs python-can (pip install python-can, or apt python3-can). Never point this at the real bus.
"""
import argparse
import math
import struct
import threading
import time

import can

ODRIVE_NODES = [1, 2, 3, 4]
ROBSTRIDE_IDS = [11, 14]
P_MAX, V_MAX, T_MAX, KP_MAX, KD_MAX = 4 * math.pi, 44.0, 17.0, 500.0, 5.0


def u16(x, lo, hi):
    x = min(max(x, lo), hi)
    return int((x - lo) * 65535.0 / (hi - lo) + 0.5)


def f16(u, lo, hi):
    return lo + (hi - lo) * u / 65535.0


class ODrive:
    def __init__(self, node):
        self.node, self.state, self.error = node, 1, 0
        self.pos, self.vel, self.input_vel = 0.0, 0.0, 0.0


class Robstride:
    def __init__(self, motor):
        self.motor, self.mode, self.fault = motor, 0, 0
        self.pos, self.vel, self.target, self.kp, self.kd = 0.0, 0.0, 0.0, 0.0, 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--interface', default='can_karr')
    ap.add_argument('--host-id', type=int, default=0xFD)
    args = ap.parse_args()
    bus = can.Bus(interface='socketcan', channel=args.interface, receive_own_messages=False)
    odrives = {n: ODrive(n) for n in ODRIVE_NODES}
    motors = {m: Robstride(m) for m in ROBSTRIDE_IDS}
    lock = threading.Lock()

    def rs_feedback(m, host):
        arb = (2 << 24) | (m.mode << 22) | (m.fault << 16) | (m.motor << 8) | host
        data = struct.pack('>HHHH', u16(m.pos, -P_MAX, P_MAX), u16(m.vel, -V_MAX, V_MAX), u16(0.0, -T_MAX, T_MAX), 300)
        bus.send(can.Message(arbitration_id=arb, data=data, is_extended_id=True))

    def rx():
        for msg in bus:
            with lock:
                if msg.is_extended_id:
                    typ, area2, motor = msg.arbitration_id >> 24, (msg.arbitration_id >> 8) & 0xFFFF, msg.arbitration_id & 0xFF
                    m = motors.get(motor)
                    if m is None:
                        continue
                    host = area2 & 0xFF
                    if typ == 3:
                        m.mode = 2
                    elif typ == 4:
                        m.mode = 0
                        if msg.data[0] == 1:
                            m.fault = 0
                    elif typ == 1:
                        p, v, kp, kd = struct.unpack('>HHHH', msg.data)
                        m.target, m.kp, m.kd = f16(p, -P_MAX, P_MAX), f16(kp, 0, KP_MAX), f16(kd, 0, KD_MAX)
                        host = args.host_id
                    elif typ == 18:
                        pass  # parameter write (run_mode); accept silently
                    else:
                        continue
                    rs_feedback(m, host)
                else:
                    node, cmd = msg.arbitration_id >> 5, msg.arbitration_id & 0x1F
                    o = odrives.get(node)
                    if o is None:
                        continue
                    if cmd == 0x07:
                        o.state = struct.unpack('<I', msg.data[:4])[0]
                    elif cmd == 0x0D:
                        o.input_vel = struct.unpack('<f', msg.data[:4])[0]
                    elif cmd == 0x18:
                        o.error = 0

    threading.Thread(target=rx, daemon=True).start()
    dt = 0.01
    print(f'fake ODrives {ODRIVE_NODES} and RobStrides {ROBSTRIDE_IDS} on {args.interface}')
    while True:
        t0 = time.monotonic()
        with lock:
            for o in odrives.values():
                o.vel = o.input_vel if o.state == 8 else 0.0
                o.pos += o.vel * dt
                bus.send(can.Message(arbitration_id=(o.node << 5) | 0x01, data=struct.pack('<IBBBB', o.error, o.state, 0, 0, 0),
                                     is_extended_id=False))
                bus.send(can.Message(arbitration_id=(o.node << 5) | 0x09, data=struct.pack('<ff', o.pos, o.vel),
                                     is_extended_id=False))
            for m in motors.values():
                if m.mode == 2 and m.kp > 0:
                    m.vel = max(-V_MAX, min(V_MAX, (m.target - m.pos) * 20.0))  # first-order follow
                else:
                    m.vel = 0.0
                m.pos += m.vel * dt
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


if __name__ == '__main__':
    main()
