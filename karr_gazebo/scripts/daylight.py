"""Daylight model for the site worlds (ROS-free; used by build_site.py, igvc.launch.py and set_time.py).

lighting(time) -> everything Gazebo needs for a local time on the site's date: sun direction, colour and strength,
sky/ambient level and tint, moon, and whether the lot's light poles are on (from POLES_ON_MIN after sunset until the
same before sunrise: tall poles on a photocell come on late).

The sky box that gz-rendering draws (and that every material uses as its environment map) can't be dimmed while the
sim runs, so the sky level is chosen when the world starts (igvc.launch.py time:=...). set_time.py then moves the sun,
moon and pole lights at run time.
"""
import datetime as dt
import math

POLES_ON_MIN = 17           # light poles switch on this long after sunset (and off this long before sunrise)


def sun_direction(date, local_time, utc_offset, lat, lon):
    """Direction the sunlight travels (ENU unit vector), azimuth (deg from N, CW) and elevation (deg). NOAA approx."""
    d = dt.datetime.fromisoformat(f'{date}T{local_time}') - dt.timedelta(hours=utc_offset)
    doy = d.timetuple().tm_yday
    g = 2 * math.pi / 365 * (doy - 1 + (d.hour - 12) / 24)
    decl = 0.006918 - 0.399912 * math.cos(g) + 0.070257 * math.sin(g) - 0.006758 * math.cos(2 * g) \
        + 0.000907 * math.sin(2 * g)
    eqt = 229.18 * (0.000075 + 0.001868 * math.cos(g) - 0.032077 * math.sin(g) - 0.014615 * math.cos(2 * g)
                    - 0.040849 * math.sin(2 * g))
    tst = d.hour * 60 + d.minute + d.second / 60 + eqt + 4 * lon
    ha = math.radians(tst / 4 - 180)
    la = math.radians(lat)
    zen = math.acos(max(-1.0, min(1.0, math.sin(la) * math.sin(decl) + math.cos(la) * math.cos(decl) * math.cos(ha))))
    az = math.atan2(math.sin(ha), math.cos(ha) * math.sin(la) - math.tan(decl) * math.cos(la)) + math.pi
    el = math.pi / 2 - zen
    to_sun = (math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el))
    return tuple(-c for c in to_sun), math.degrees(az), math.degrees(el)


def minutes(hhmm):
    h, m = hhmm.split(':')[:2]
    return int(h) * 60 + int(m)


def hhmm(mins):
    mins = int(round(mins)) % 1440
    return f'{mins // 60:02d}:{mins % 60:02d}'


def sun_events(date, utc_offset, lat, lon):
    """(sunrise, sunset) in local minutes after midnight (elevation crosses -0.83 deg)."""
    el = [sun_direction(date, hhmm(m), utc_offset, lat, lon)[2] for m in range(1440)]
    rise = next(m for m in range(1, 1440) if el[m - 1] < -0.83 <= el[m])
    set_ = next(m for m in range(720, 1440) if el[m - 1] >= -0.83 > el[m])
    return rise, set_


def lerp(a, b, t):
    t = max(0.0, min(1.0, t))
    return tuple(x + (y - x) * t for x, y in zip(a, b))


def lighting(date, local_time, utc_offset, lat, lon):
    sdir, az, el = sun_direction(date, local_time, utc_offset, lat, lon)
    rise, set_ = sun_events(date, utc_offset, lat, lon)
    m = minutes(local_time)
    poles = m >= set_ + POLES_ON_MIN or m <= rise - POLES_ON_MIN
    # sun: white high up, golden near the horizon, gone below it
    sun_col = lerp((1.0, 0.58, 0.30), (1.0, 0.97, 0.92), (el - 2) / 18)
    sun_int = 0.0 if el <= -0.5 else min(1.0, 0.35 + el / 12)
    # sky box (= environment light) level and tint, and the flat ambient term
    if el > 10:
        phase, sky, tint = 'day', 1.0, (1.0, 1.0, 1.0)
    elif el > 0:
        phase, sky, tint = 'golden hour', 0.55 + 0.045 * el, lerp((1.0, 0.78, 0.62), (1.0, 1.0, 1.0), el / 10)
    elif el > -6:
        phase, sky, tint = 'twilight', 0.12 + 0.07 * (el + 6), lerp((0.55, 0.62, 0.95), (1.0, 0.72, 0.62), (el + 6) / 6)
    else:
        phase, sky, tint = 'night', 0.03, (0.55, 0.65, 1.0)
    amb = tuple(round(c * sky * 0.62, 3) for c in tint)
    # moon (stylised: fixed direction, cool, faint), only when the sun is down
    moon_int = 0.0 if el > -3 else min(1.0, (-3 - el) / 6)
    return dict(phase=phase, time=local_time, sun_dir=sdir, sun_az=az, sun_el=el, sun_color=sun_col,
                sun_intensity=round(sun_int, 3), sky=round(sky, 3), sky_tint=tuple(round(c, 3) for c in tint),
                ambient=amb, moon_intensity=round(moon_int, 3), poles_on=poles, sunrise=hhmm(rise), sunset=hhmm(set_),
                poles_from=hhmm(set_ + POLES_ON_MIN), poles_until=hhmm(rise - POLES_ON_MIN))


MOON_DIR = (0.35, -0.45, -0.82)                  # from the south-east, fairly high
MOON_COLOR = (0.55, 0.62, 0.85)
POLE_COLOR = (1.0, 0.93, 0.80)                   # LED area lights, ~4000 K


def recolor_sky(src, dst, scale, tint):
    """Copy gz-rendering's DXT1 sky cubemap with every colour scaled and tinted (block endpoints rewritten, so it
    stays a small compressed cubemap)."""
    import numpy as np
    raw = bytearray(open(src, 'rb').read())
    if raw[84:88] != b'DXT1':
        raise ValueError(f'{src}: expected a DXT1 cubemap')
    blocks = np.frombuffer(bytes(raw[128:]), dtype=np.uint16).reshape(-1, 4).copy()
    c0, c1 = blocks[:, 0].astype(np.int32), blocks[:, 1].astype(np.int32)
    four = c0 > c1

    def conv(c):
        r, g, b = (c >> 11) & 31, (c >> 5) & 63, c & 31
        r = np.clip(np.round(r * scale * tint[0]), 0, 31).astype(np.int32)
        g = np.clip(np.round(g * scale * tint[1]), 0, 63).astype(np.int32)
        b = np.clip(np.round(b * scale * tint[2]), 0, 31).astype(np.int32)
        return (r << 11) | (g << 5) | b
    n0, n1 = conv(c0), conv(c1)
    idx = blocks[:, 2].astype(np.uint32) | (blocks[:, 3].astype(np.uint32) << 16)
    # keep each block in its mode: 4-colour blocks need c0 > c1, 3-colour blocks c0 <= c1
    swap = (four & (n0 < n1)) | (~four & (n0 > n1))
    n0, n1 = np.where(swap, n1, n0), np.where(swap, n0, n1)
    flip4 = swap & four                              # 0<->1 and 2<->3: flip the low bit of every 2-bit code
    idx = np.where(flip4, idx ^ 0x55555555, idx)
    flip3 = swap & ~four                             # 0<->1 only (2 = middle, 3 = transparent stay)
    is01 = ~((idx >> 1) & 0x55555555) & 0x55555555   # codes 0 or 1 (high bit clear)
    idx = np.where(flip3, idx ^ (is01 & 0x55555555), idx)
    eq = four & (n0 == n1)                           # equal endpoints would switch to 3-colour mode
    n0 = np.where(eq & (n0 < 65535), n0 + 1, n0)
    n1 = np.where(eq & (n0 == n1), n1 - 1, n1)
    blocks[:, 0], blocks[:, 1] = n0.astype(np.uint16), n1.astype(np.uint16)
    blocks[:, 2], blocks[:, 3] = (idx & 0xFFFF).astype(np.uint16), (idx >> 16).astype(np.uint16)
    with open(dst, 'wb') as f:
        f.write(bytes(raw[:128]) + blocks.tobytes())


POLE_LEVEL = 0.42           # pole brightness. All light levels go into the colour: gz treats <intensity> as on/off
MOON_LEVEL = 0.10
POLE_SPOT = dict(range=50, constant=0.5, linear=0.03, quadratic=0.002, inner=1.8, outer=2.8, falloff=1.0)   # angles: full cone (rad)
SKY_URI = 'model://karr_sky/sky.dds'


def lamp_light(lamp, on):
    """SDF spot light for one luminaire (no shadows: cheap enough for every pole)."""
    name, x, y, z = lamp
    P = POLE_SPOT
    c = ' '.join(f'{v * POLE_LEVEL:.3f}' for v in POLE_COLOR)
    return (f'<light type="spot" name="{name}"><cast_shadows>false</cast_shadows><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>'
            f'<diffuse>{c} 1</diffuse><specular>0.3 0.3 0.3 1</specular>'
            f'<attenuation><range>{P["range"]}</range><constant>{P["constant"]}</constant><linear>{P["linear"]}</linear>'
            f'<quadratic>{P["quadratic"]}</quadratic></attenuation><direction>0 0 -1</direction>'
            f'<spot><inner_angle>{P["inner"]}</inner_angle><outer_angle>{P["outer"]}</outer_angle>'
            f'<falloff>{P["falloff"]}</falloff></spot>'
            f'<intensity>{1.0 if on else 0.0}</intensity></light>')


def glow_model(lamps):
    """Bright lamp faces (emissive, unlit look) under every luminaire: what a camera sees of a lit pole."""
    vis = ''.join(f'<visual name="{n}"><pose>{x:.2f} {y:.2f} {z - 0.09:.2f} 0 0 0</pose><geometry><box><size>0.62 0.3 '
                  f'0.02</size></box></geometry><material><ambient>1 0.95 0.85 1</ambient><diffuse>1 0.95 0.85 1'
                  f'</diffuse><emissive>1 0.96 0.88 1</emissive></material></visual>' for n, x, y, z in lamps)
    return f'<model name="lamp_glow"><static>true</static><link name="link">{vis}</link></model>'


def lighting_sdf(L, lamps):
    """Scene + lights block of a site world for lighting(...) result L. Kept between <!-- LIGHTING --> markers."""
    a = ' '.join(map(str, L['ambient']))
    sd, sc = L['sun_dir'], ' '.join(f'{v * L["sun_intensity"]:.3f}' for v in L['sun_color'])
    mc = ' '.join(f'{v * MOON_LEVEL * L["moon_intensity"]:.3f}' for v in MOON_COLOR)
    # gz-sim 8 always draws its stock (daylight) sky box, whatever cubemap_uri says; so the box is shown by day and
    # in golden hour, and after sunset the background is a plain dark colour. Surfaces still get the recoloured
    # cubemap as their environment map.
    bg = ' '.join(f'{v * L["sky"] * t:.3f}' for v, t in zip((0.72, 0.84, 0.94), L['sky_tint']))
    sky = f'<sky><cubemap_uri>{SKY_URI}</cubemap_uri></sky>' if L['phase'] in ('day', 'golden hour') else ''
    s = (f'<!-- LIGHTING {L["time"]} ({L["phase"]}): sun az {L["sun_az"]:.0f} el {L["sun_el"]:.0f}, sunset '
         f'{L["sunset"]}, poles on {L["poles_from"]}-{L["poles_until"]}. Written by daylight.py; igvc.launch.py '
         f'time:=HH:MM rewrites it. -->\n'
         f'    <scene><ambient>{a} 1</ambient><background>{bg} 1</background><shadows>true</shadows><grid>false</grid>'
         f'{sky}</scene>\n'
         f'    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 80 0 0 0</pose>'
         f'<diffuse>{sc} 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>{sd[0]:.3f} {sd[1]:.3f} {sd[2]:.3f}'
         f'</direction><intensity>{1.0 if L["sun_intensity"] > 0 else 0.0}</intensity></light>\n'
         f'    <light type="directional" name="moon"><cast_shadows>false</cast_shadows><pose>0 0 80 0 0 0</pose>'
         f'<diffuse>{mc} 1</diffuse><specular>0 0 0 1</specular><direction>{MOON_DIR[0]} {MOON_DIR[1]} {MOON_DIR[2]}'
         f'</direction><intensity>{1.0 if L["moon_intensity"] > 0 else 0.0}</intensity></light>\n')
    s += ''.join(f'    {lamp_light(lp, L["poles_on"])}\n' for lp in lamps)
    if L['poles_on']:
        s += f'    {glow_model(lamps)}\n'
    return s + '    <!-- /LIGHTING -->'


def set_lighting_block(world_xml, L, lamps):
    a, b = world_xml.index('<!-- LIGHTING'), world_xml.index('<!-- /LIGHTING -->') + len('<!-- /LIGHTING -->')
    return world_xml[:a] + lighting_sdf(L, lamps) + world_xml[b:]
