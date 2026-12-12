#!/usr/bin/env python3
"""Steering trim: nudge the steering "straight" while driving, then save it.

Drive straight (teleop / joystick) and nudge until the robot holds its line with zero angular command:

  ros2 run karr_control steering_trim.py          # interactive, keys below
  ros2 run karr_control steering_trim.py --show   # print the current trim and exit

  a / d    both front wheels 0.1 deg left / right   (robot pulls right -> press a)
  A / D    both 0.5 deg
  j / l    FL only 0.1 deg left / right   (toe: only if one wheel visibly points off)
  u / o    FR only 0.1 deg left / right
  0        back to the saved values
  s        save to ~/.ros/karr_steering_trim.yaml (robot.launch.py loads it at start)
  q        quit (unsaved changes stay active until karr_drive restarts)

How it works: karr_drive has one parameter per steered wheel, steering_trim.<module> (rad, + = left, |trim| <= 0.1).
It is added to every steering command and taken off the measured angle, so the rest of the stack (kinematics,
odometry, Nav2) still sees "0 = straight". This tool only calls the standard parameter services of /karr_drive.
More than ~5 deg of trim means the RobStride zero itself is off: re-center with `robstride_tool.py center`.
"""
import argparse
import math
import os
import sys
import termios
import tty

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters

SAVE = os.path.expanduser('~/.ros/karr_steering_trim.yaml')
LIMIT = 0.1
KEYS = {'a': ('fl fr', +0.1), 'd': ('fl fr', -0.1), 'A': ('fl fr', +0.5), 'D': ('fl fr', -0.5),
        'j': ('fl', +0.1), 'l': ('fl', -0.1), 'u': ('fr', +0.1), 'o': ('fr', -0.1)}


def call(node, cli, req):
    if not cli.wait_for_service(timeout_sec=3.0):
        sys.exit(f'{cli.srv_name} not available: is robot.launch.py running?')
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
    if fut.result() is None:
        sys.exit(f'{cli.srv_name}: no answer')
    return fut.result()


def save(trim):
    os.makedirs(os.path.dirname(SAVE), exist_ok=True)
    with open(SAVE, 'w') as f:
        f.write('# Written by steering_trim.py. rad, + = left. Loaded by karr_bringup robot.launch.py.\n')
        f.write('karr_drive:\n  ros__parameters:\n')
        for m, v in trim.items():
            f.write(f'    steering_trim.{m}: {v:.5f}   # {math.degrees(v):+.2f} deg\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--node', default='/karr_drive')
    ap.add_argument('--modules', nargs='+', default=['fl', 'fr'])
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('steering_trim')
    get = node.create_client(GetParameters, a.node + '/get_parameters')
    put = node.create_client(SetParameters, a.node + '/set_parameters')
    names = [f'steering_trim.{m}' for m in a.modules]
    res = call(node, get, GetParameters.Request(names=names))
    trim = {m: v.double_value for m, v in zip(a.modules, res.values)}
    saved = dict(trim)
    line = lambda: '  '.join(f'{m.upper()} {math.degrees(v):+5.2f} deg' for m, v in trim.items())  # noqa: E731
    if a.show or not sys.stdin.isatty():
        print(line())
        return

    def apply(new):
        req = SetParameters.Request(parameters=[
            Parameter(name=f'steering_trim.{m}',
                      value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v))
            for m, v in new.items()])
        r = call(node, put, req)
        bad = [x.reason for x in r.results if not x.successful]
        if bad:
            return bad[0]
        trim.update(new)
        return ''

    print(next(p for p in __doc__.split('\n\n') if p.startswith('  a / d')))
    old = termios.tcgetattr(sys.stdin)
    msg = ''
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            print(f'\r  {line()}   {msg:<40}', end='', flush=True)
            k = sys.stdin.read(1)
            msg = ''
            if k == 'q':
                break
            if k == 's':
                save(trim)
                saved = dict(trim)
                msg = f'saved to {SAVE}'
            elif k == '0':
                msg = apply(dict(saved)) or 'reverted'
            elif k in KEYS:
                mods, deg = KEYS[k]
                new = {m: trim[m] + math.radians(deg) for m in mods.split() if m in trim}
                if any(abs(v) > LIMIT + 1e-9 for v in new.values()):
                    msg = 'limit 5.7 deg: re-center the RobStride zero'
                else:
                    msg = apply(new)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print()
        if trim != saved:
            print(f'Not saved: active until karr_drive restarts. Saved values: '
                  + '  '.join(f'{m.upper()} {math.degrees(v):+.2f}' for m, v in saved.items()))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
