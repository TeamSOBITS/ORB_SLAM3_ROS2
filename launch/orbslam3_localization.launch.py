#!/usr/bin/env python3
"""Localize in a map saved by /orbslam3/save_map (map is fixed, not updated).

Loads <map>.yaml (the settings copy written next to <map>.osa, whose
System.LoadAtlasFromFile points at the map) and starts orbslam3.launch.py with
localization_only:=true and without the map saver window. Camera frames are
matched against the loaded map; /orbslam3/odom and /orbslam3/path are published
in its "map" frame once the camera is relocalized.

  ros2 launch orbslam3 orbslam3_localization.launch.py \
    mode:=stereo-inertial map_file:=<name or path to <name>.yaml>

Every other orbslam3.launch.py argument (topics, rviz, use_sim_time, ...) can
be passed as well and is forwarded.
"""
import os
import re

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# Same default as orbslam3.launch.py: <package source>/map (symlink-install),
# else ./map under the launch working directory.
_SRC_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_MAP_DIR = (
    os.path.join(_SRC_ROOT, 'map')
    if os.path.isfile(os.path.join(_SRC_ROOT, 'package.xml'))
    else os.path.join(os.getcwd(), 'map'))

LOAD_KEY_RE = re.compile(r'^\s*System\.LoadAtlasFromFile\s*:\s*"?([^"#\n]*?)"?\s*(#.*)?$', re.M)


def resolve_map_yaml(map_file: str, map_dir: str) -> str:
    """map_file may be a path to <name>.yaml (or .osa), or a bare map name in map_dir."""
    if not map_file:
        raise RuntimeError(
            "map_file is required: a saved map name in map_dir, or a path to <name>.yaml.")
    path = os.path.expanduser(map_file)
    if not os.path.isabs(path) and os.sep not in path:
        path = os.path.join(os.path.expanduser(map_dir), path)
    path = os.path.abspath(path)
    root, ext = os.path.splitext(path)
    if ext in ('.osa', ''):
        path = root + '.yaml'
    if not os.path.isfile(path):
        raise RuntimeError(f"map settings file not found: '{path}'")
    return path


def check_atlas_file(map_yaml: str) -> str:
    with open(map_yaml) as f:
        m = LOAD_KEY_RE.search(f.read())
    if not m or not m.group(1).strip():
        raise RuntimeError(
            f"'{map_yaml}' has no System.LoadAtlasFromFile entry; "
            "use a <name>.yaml written by /orbslam3/save_map.")
    atlas = m.group(1).strip()
    if not os.path.isabs(atlas):
        raise RuntimeError(
            f"System.LoadAtlasFromFile in '{map_yaml}' is relative ('{atlas}'); "
            "it would be resolved against the node's working directory. Use an absolute path.")
    if not os.path.isfile(atlas + '.osa'):
        raise RuntimeError(f"map file not found: '{atlas}.osa' (from '{map_yaml}')")
    return atlas + '.osa'


def check_mode(map_yaml: str, mode: str):
    """The saved settings copy tells which mode the map was built in (IMU.* keys)."""
    if mode not in ('stereo', 'stereo-inertial'):
        raise RuntimeError(f"Invalid mode '{mode}': expected 'stereo' or 'stereo-inertial'.")
    with open(map_yaml) as f:
        has_imu = re.search(r'^\s*IMU\.', f.read(), re.M) is not None
    if mode == 'stereo-inertial' and not has_imu:
        raise RuntimeError(
            f"'{map_yaml}' has no IMU.* settings: the map was saved in 'stereo' mode. "
            "Use mode:=stereo.")
    if mode == 'stereo' and has_imu:
        raise RuntimeError(
            f"'{map_yaml}' has IMU.* settings: the map was saved in 'stereo-inertial' mode. "
            "Use mode:=stereo-inertial.")


def launch_setup(context, *args, **kwargs):
    map_file = LaunchConfiguration('map_file').perform(context)
    map_dir = LaunchConfiguration('map_dir').perform(context)
    mode = LaunchConfiguration('mode').perform(context)

    map_yaml = resolve_map_yaml(map_file, map_dir)
    atlas = check_atlas_file(map_yaml)
    check_mode(map_yaml, mode)
    print(f"[orbslam3_localization] mode={mode} settings={map_yaml} map={atlas}")

    main_launch = os.path.join(
        get_package_share_directory('orbslam3'), 'launch', 'orbslam3.launch.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(main_launch),
            launch_arguments={
                'mode': mode,
                'config_file': map_yaml,
                'localization_only': 'true',
                'map_gui': 'false',
            }.items(),
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'mode',
            default_value='stereo',
            description="'stereo' or 'stereo-inertial'. Must match the mode the map was saved in.",
        ),
        DeclareLaunchArgument(
            'map_file',
            default_value='',
            description=(
                'Saved map: a name in map_dir (e.g. map_20261001_120000), '
                'or a path to <name>.yaml / <name>.osa.'
            ),
        ),
        DeclareLaunchArgument(
            'map_dir',
            default_value=DEFAULT_MAP_DIR,
            description='Folder searched when map_file is a bare name.',
        ),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
