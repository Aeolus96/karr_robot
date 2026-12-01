#!/usr/bin/env python3
"""Set the time of day in a running site world (date from site.yaml, June 1): sun position and colour, moon, and the
lot's light poles (on 17 min after sunset). Optionally sweep through a time range, e.g. golden hour into night.

    ros2 run karr_gazebo set_time.py 20:40                          # jump
    ros2 run karr_gazebo set_time.py 20:30 --to 21:45 --minutes 5   # sweep 20:30 -> 21:45 over 5 real minutes
    ros2 run karr_gazebo set_time.py --info                         # sunrise, sunset, poles on/off times

The sky box (also the environment light on every surface) is fixed when the world starts, so for a big jump (day <->
night) start the sim at that time instead: ros2 launch karr_gazebo igvc.launch.py time:=21:40. This script warns when
the sky no longer matches.
"""
import argparse
import os
import time

import yaml


def light_msg(Light, name, kind, pose=None, direction=None, color=(1, 1, 1), intensity=1.0, shadows=False, spot=None):
    """Complete gz Light message (light_config replaces every field, so pose, range and cone must be sent too)."""
    m = Light()
    m.name, m.type, m.cast_shadows, m.intensity = name, kind, shadows, float(intensity)
    m.diffuse.r, m.diffuse.g, m.diffuse.b, m.diffuse.a = *color, 1.0
    m.specular.r = m.specular.g = m.specular.b = 0.1
    m.specular.a = 1.0
    if pose:
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pose
        m.pose.orientation.w = 1.0
    if direction:
        m.direction.x, m.direction.y, m.direction.z = direction
    if spot:
        m.range, m.attenuation_constant = spot['range'], spot['constant']
        m.attenuation_linear, m.attenuation_quadratic = spot['linear'], spot['quadratic']
        m.spot_inner_angle, m.spot_outer_angle, m.spot_falloff = spot['inner'], spot['outer'], spot['falloff']
    return m


class Sky:
    def __init__(self, world):
        from ament_index_python.packages import get_package_share_directory
        from gz.transport13 import Node
        share = get_package_share_directory('karr_gazebo')
        self.cfg = yaml.safe_load(open(os.path.join(share, 'models', world, 'site_info.yaml')))
        self.world, self.node, self.glow = world, Node(), None
        st = os.path.join(os.path.expanduser('~'), '.ros', 'karr_sky', 'state.yaml')
        self.launched = yaml.safe_load(open(st)) if os.path.exists(st) else None

    def lighting(self, t):
        import daylight
        s, d = self.cfg['sun'], self.cfg['datum']
        return daylight.lighting(s['date'], t, s['utc_offset'], d['lat'], d['lon'])

    def apply(self, t, quiet=False):
        import daylight
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.light_pb2 import Light
        L = self.lighting(t)
        req = lambda srv, m, typ: self.node.request(f'/world/{self.world}/{srv}', m, typ, Boolean, 3000)  # noqa: E731
        # brightness goes into the colour (gz treats intensity as on/off)
        req('light_config', light_msg(Light, 'sun', Light.DIRECTIONAL, (0, 0, 80), L['sun_dir'],
                                      tuple(c * L['sun_intensity'] for c in L['sun_color']),
                                      1.0 if L['sun_intensity'] > 0 else 0.0, True), Light)
        req('light_config', light_msg(Light, 'moon', Light.DIRECTIONAL, (0, 0, 80), daylight.MOON_DIR,
                                      tuple(c * daylight.MOON_LEVEL * L['moon_intensity'] for c in daylight.MOON_COLOR),
                                      1.0 if L['moon_intensity'] > 0 else 0.0), Light)
        lamps = self.cfg.get('lamps') or []
        if L['poles_on'] != self.glow:
            for name, x, y, z in lamps:
                req('light_config', light_msg(Light, name, Light.SPOT, (x, y, z), (0, 0, -1),
                                              tuple(c * daylight.POLE_LEVEL for c in daylight.POLE_COLOR),
                                              1.0 if L['poles_on'] else 0.0, spot=daylight.POLE_SPOT), Light)
            e = Entity(); e.name, e.type = 'lamp_glow', Entity.MODEL
            req('remove', e, Entity)
            if L['poles_on']:
                f = EntityFactory(); f.sdf = f'<sdf version="1.9">{daylight.glow_model(lamps)}</sdf>'
                req('create', f, EntityFactory)
            self.glow = L['poles_on']
        if not quiet:
            msg = (f"{t} {L['phase']}: sun az {L['sun_az']:.0f} el {L['sun_el']:.1f}, poles "
                   f"{'on' if L['poles_on'] else 'off'}")
            if self.launched and abs(L['sky'] - self.launched['sky']) > 0.25 * max(L['sky'], self.launched['sky']):
                msg += (f"  (sky was set for {self.launched['time']}; for a matching sky start with "
                        f"igvc.launch.py time:={t})")
            print(msg)
        return L


def main():
    import daylight
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('time', nargs='?', help='local time HH:MM')
    ap.add_argument('--to', help='sweep to this time')
    ap.add_argument('--minutes', type=float, default=5.0, help='sweep duration (real minutes)')
    ap.add_argument('--world', default='igvc_ou')
    ap.add_argument('--info', action='store_true')
    a, _ = ap.parse_known_args()
    sky = Sky(a.world)
    if a.info or not a.time:
        L = sky.lighting('12:00')
        print(f"{sky.cfg['sun']['date']}: sunrise {L['sunrise']}, sunset {L['sunset']}, poles on {L['poles_from']} - "
              f"{L['poles_until']}. Golden hour ~{daylight.hhmm(daylight.minutes(L['sunset']) - 60)} - {L['sunset']}.")
        return
    sky.glow = None
    if not a.to:
        sky.apply(a.time)
        return
    t0, t1 = daylight.minutes(a.time), daylight.minutes(a.to)
    if t1 < t0:
        t1 += 1440
    steps = max(1, int(a.minutes * 60))                  # one update per real second
    last = None
    for k in range(steps + 1):
        t = daylight.hhmm(t0 + (t1 - t0) * k / steps)
        if t != last:
            sky.apply(t, quiet=t[-1] not in '05')
            last = t
        time.sleep(a.minutes * 60 / steps)


if __name__ == '__main__':
    main()
