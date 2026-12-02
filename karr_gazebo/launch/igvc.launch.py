"""K.A.R.R. on the IGVC Self-Drive site with a course: site world + robot at the course start + course_manager.

  ros2 launch karr_gazebo igvc.launch.py                              # course igvc2026_full
  ros2 launch karr_gazebo igvc.launch.py course:=empty cameras:=false
  ros2 launch karr_gazebo igvc.launch.py course:=/path/to/test.yaml rviz:=false teleop:=false   # headless
  ros2 launch karr_gazebo igvc.launch.py gui:=true                    # Gazebo window (drag objects, look around)
  ros2 launch karr_gazebo igvc.launch.py time:=21:40                 # dusk/night: sky, sun, moon, pole lights

time:=HH:MM (local, on the site's date, June 1) sets the sky box, which is also the environment light on every surface
and can't change while Gazebo runs. Sun, moon and poles can: ros2 run karr_gazebo set_time.py 21:30 (or a sweep).

Every sim.launch.py argument is passed through (steering_mode, gps_mode, cameras, lidar, gui, rviz, teleop).
Reset the course (knocked-over barrels, pedestrians):  ros2 service call /course/reset std_srvs/srv/Trigger
"""
import math
import os
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PASS = ['gui', 'rviz', 'teleop', 'steering_mode', 'gps_mode', 'cameras', 'lidar']


def sky_world(share, site, t):
    """Time of day: recoloured sky model + world with matching sun/moon/poles, written under ~/.ros/karr_sky."""
    sys.path.insert(0, os.path.join(get_package_prefix('karr_gazebo'), 'lib', 'karr_gazebo'))
    import daylight
    info = yaml.safe_load(open(os.path.join(share, 'models', site, 'site_info.yaml')))
    s, d = info['sun'], info['datum']
    t = t or s['local_time']
    L = daylight.lighting(s['date'], t, s['utc_offset'], d['lat'], d['lon'])
    base = os.path.join(os.path.expanduser('~'), '.ros', 'karr_sky')
    sky = os.path.join(base, 'karr_sky')
    os.makedirs(sky, exist_ok=True)
    daylight.recolor_sky(os.path.join(share, 'models', 'karr_sky', 'sky.dds'), os.path.join(sky, 'sky.dds'),
                         L['sky'], L['sky_tint'])
    with open(os.path.join(sky, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?><model><name>karr_sky</name><version>1.0</version><description>Sky for {t} '
                f'({L["phase"]}), written by igvc.launch.py</description></model>\n')
    world = daylight.set_lighting_block(open(os.path.join(share, 'worlds', site + '.sdf')).read(), L, info.get('lamps') or [])
    path = os.path.join(base, f'{site}.sdf')
    with open(path, 'w') as f:
        f.write(world)
    with open(os.path.join(base, 'state.yaml'), 'w') as f:
        yaml.safe_dump({'time': t, 'sky': L['sky'], 'phase': L['phase']}, f)
    print(f"[igvc.launch] {s['date']} {t}: {L['phase']}, sun el {L['sun_el']:.1f} deg, sunset {L['sunset']}, "
          f"poles {'on' if L['poles_on'] else 'off'} (on {L['poles_from']}-{L['poles_until']})")
    return path, base


def _setup(context):
    share = get_package_share_directory('karr_gazebo')
    course = LaunchConfiguration('course').perform(context)
    sys.path.insert(0, os.path.join(get_package_prefix('karr_gazebo'), 'lib', 'karr_gazebo'))
    from course_manager import course_path                         # shipped name, courses/local name, or a path
    path = course_path(course)
    c = yaml.safe_load(open(path))
    site = c.get('site', 'igvc_ou')
    st = c['start']
    t = np.load(os.path.join(share, 'models', site, 'terrain_height.npz'))
    i = int((float(t['n1']) - st['n']) / float(t['res']))
    j = int((st['e'] - float(t['e0'])) / float(t['res']))
    z = float(t['z'][i, j]) + 0.05
    world, sky_dir = sky_world(share, site, LaunchConfiguration('time').perform(context))
    args = {k: LaunchConfiguration(k) for k in PASS}
    args.update(world=world, x=str(st['e']), y=str(st['n']), z=f'{z:.3f}',
                yaw=str(math.radians(st.get('yaw_deg', 0.0))))
    return [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', sky_dir, prepend=True),     # our karr_sky model first
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
                                 launch_arguments=args.items()),
        Node(package='karr_gazebo', executable='course_manager.py', output='screen',
             parameters=[{'course': path, 'world': site, 'robot': 'karr'}]),   # sim time from Gazebo's pose stamps, no /clock
    ]


def generate_launch_description():
    defaults = dict(gui='false', rviz='true', teleop='true', steering_mode='front', gps_mode='dual', cameras='true',
                    lidar='true')
    return LaunchDescription([
        DeclareLaunchArgument('time', default_value='',
                              description="Local time HH:MM on the site's date (default: site.yaml, 15:00)"),
        DeclareLaunchArgument('course', default_value='igvc2026_full',
                              description='Course: a name in karr_gazebo/courses or courses/local, or a full path'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=_setup),
    ])
