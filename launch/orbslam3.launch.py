#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# mode -> executable name (matches the CMakeLists.txt install targets)
MODE_EXECUTABLES = {
    'mono': 'mono',
    'rgbd': 'rgbd',
    'stereo': 'stereo',
    'stereo-inertial': 'stereo-inertial',
}

# mode -> default settings YAML, relative to the package share directory.
# 'mono' / 'stereo' / 'stereo-inertial' default to the Int-Ball2 simulator
# settings; 'rgbd' keeps the RealSense D435i file.
MODE_DEFAULT_CONFIG = {
    'mono': 'config/mono.yaml',
    'rgbd': 'config/rgb-d/RealSense_D435i.yaml',
    'stereo': 'config/stereo.yaml',
    'stereo-inertial': 'config/stereo_imu.yaml',
}


# Modes whose node supports the localization_only parameter (fixed loaded map).
LOCALIZATION_MODES = ('stereo', 'stereo-inertial')

# imu_msg_type values. 'ib2' inserts ib2_imu_relay.py (ib2_msgs/IMU ->
# sensor_msgs/Imu) in front of the stereo-inertial node.
IMU_MSG_TYPES = ('sensor_msgs', 'ib2')
IB2_RELAY_OUTPUT_TOPIC = '/orbslam3/imu'

DEFAULT_VOCABULARY_FILE = os.path.join(
    os.path.expanduser('~'), 'ORB_SLAM3', 'Vocabulary', 'ORBvoc.txt')

# Saved maps go to <package source>/map. The package is built with
# --symlink-install, so this file resolves to the source tree; otherwise fall
# back to ./map under the launch working directory.
_SRC_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_MAP_DIR = (
    os.path.join(_SRC_ROOT, 'map')
    if os.path.isfile(os.path.join(_SRC_ROOT, 'package.xml'))
    else os.path.join(os.getcwd(), 'map'))


def resolve_bool_arg(value: str, name: str) -> str:
    normalized = value.strip().lower()
    if normalized not in ('true', 'false'):
        raise RuntimeError(
            f"Invalid value '{value}' for '{name}': expected 'true' or 'false'."
        )
    return normalized


def launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    vocabulary_file = LaunchConfiguration('vocabulary_file').perform(context)
    config_file = LaunchConfiguration('config_file').perform(context)
    rectify = LaunchConfiguration('rectify').perform(context)
    equalize = LaunchConfiguration('equalize').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    rviz_enabled = LaunchConfiguration('rviz').perform(context)
    map_gui = LaunchConfiguration('map_gui').perform(context)
    map_dir = LaunchConfiguration('map_dir').perform(context)
    map_name = LaunchConfiguration('map_name').perform(context)
    localization_only = LaunchConfiguration('localization_only').perform(context)
    map_frame_id = LaunchConfiguration('map_frame_id').perform(context)
    iss_alignment = resolve_bool_arg(
        LaunchConfiguration('iss_alignment').perform(context), 'iss_alignment')
    alignment_tf_cache_time = LaunchConfiguration('alignment_tf_cache_time')
    realign_on_path_reset = resolve_bool_arg(
        LaunchConfiguration('realign_on_path_reset').perform(context),
        'realign_on_path_reset')
    max_stereo_time_diff = LaunchConfiguration('max_stereo_time_diff')
    max_image_pair_buffer = LaunchConfiguration('max_image_pair_buffer')
    publish_ib2_odom_tf = resolve_bool_arg(
        LaunchConfiguration('publish_ib2_odom_tf').perform(context),
        'publish_ib2_odom_tf')
    ib2_odom_topic = LaunchConfiguration('ib2_odom_topic').perform(context)
    ib2_child_frame_id = LaunchConfiguration('ib2_child_frame_id').perform(context)

    camera_topic = LaunchConfiguration('camera_topic').perform(context)
    camera_info_topic = LaunchConfiguration('camera_info_topic').perform(context)
    rgb_topic = LaunchConfiguration('rgb_topic').perform(context)
    depth_topic = LaunchConfiguration('depth_topic').perform(context)
    left_topic = LaunchConfiguration('left_topic').perform(context)
    right_topic = LaunchConfiguration('right_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    imu_msg_type = LaunchConfiguration('imu_msg_type').perform(context)
    debug_prefix = LaunchConfiguration('debug_prefix').perform(context).strip()

    # --- Validate mode ---------------------------------------------------
    if mode not in MODE_EXECUTABLES:
        raise RuntimeError(
            f"Invalid mode '{mode}'. Must be one of: {', '.join(MODE_EXECUTABLES)}."
        )

    # --- Validate booleans -------------------------------------------------
    rectify = resolve_bool_arg(rectify, 'rectify')
    equalize = resolve_bool_arg(equalize, 'equalize')
    use_sim_time = resolve_bool_arg(use_sim_time, 'use_sim_time')
    rviz_enabled = resolve_bool_arg(rviz_enabled, 'rviz')
    map_gui = resolve_bool_arg(map_gui, 'map_gui')
    localization_only = resolve_bool_arg(localization_only, 'localization_only')
    if localization_only == 'true' and mode not in LOCALIZATION_MODES:
        raise RuntimeError(
            f"localization_only is supported in modes: {', '.join(LOCALIZATION_MODES)} "
            f"(got '{mode}')."
        )

    if imu_msg_type not in IMU_MSG_TYPES:
        raise RuntimeError(
            f"Invalid imu_msg_type '{imu_msg_type}'. "
            f"Must be one of: {', '.join(IMU_MSG_TYPES)}."
        )

    # --- Resolve/validate vocabulary file -----------------------------
    vocabulary_file = os.path.expanduser(vocabulary_file)
    if not os.path.isfile(vocabulary_file):
        raise RuntimeError(f"vocabulary_file not found: '{vocabulary_file}'")

    # --- Resolve/validate settings YAML ---------------------------------
    pkg_share = get_package_share_directory('orbslam3')
    if not config_file:
        config_file = os.path.join(pkg_share, MODE_DEFAULT_CONFIG[mode])
    elif not os.path.isabs(config_file) and not os.path.isfile(config_file):
        config_file = os.path.join(pkg_share, 'config', config_file)
    if not os.path.isfile(config_file):
        raise RuntimeError(f"config_file not found: '{config_file}'")

    # --- Build the node arguments/remaps per mode --------------------
    executable = MODE_EXECUTABLES[mode]

    if mode == 'mono':
        node_args = [vocabulary_file, config_file]
        remaps = [('camera', camera_topic), ('camera_info', camera_info_topic)]
    elif mode == 'rgbd':
        node_args = [vocabulary_file, config_file]
        remaps = [('camera/rgb', rgb_topic), ('camera/depth', depth_topic)]
    elif mode == 'stereo':
        node_args = [vocabulary_file, config_file, rectify]
        remaps = [('camera/left', left_topic), ('camera/right', right_topic)]
    else:  # stereo-inertial
        # Always pass rectify AND equalize explicitly so the node never falls
        # through to main()'s argc==4 fallback handling.
        node_args = [vocabulary_file, config_file, rectify, equalize]
        slam_imu_topic = IB2_RELAY_OUTPUT_TOPIC if imu_msg_type == 'ib2' else imu_topic
        remaps = [
            ('imu', slam_imu_topic),
            ('camera/left', left_topic),
            ('camera/right', right_topic),
        ]

    actions = []

    if mode == 'stereo-inertial' and imu_msg_type == 'ib2':
        actions.append(
            Node(
                package='orbslam3',
                executable='ib2_imu_relay.py',
                name='ib2_imu_relay',
                output='screen',
                remappings=[
                    ('imu_in', imu_topic),
                    ('imu_out', IB2_RELAY_OUTPUT_TOPIC),
                ],
                parameters=[{'use_sim_time': use_sim_time == 'true'}],
            )
        )

    node_parameters = {
        'use_sim_time': use_sim_time == 'true',
        'localization_only': localization_only == 'true',
    }
    if mode in ('rgbd', 'stereo', 'stereo-inertial'):
        node_parameters.update({
            'map_frame_id': map_frame_id,
            'camera_frame_id': 'orbslam3_camera',
        })
    if mode == 'stereo-inertial':
        node_parameters['max_stereo_time_diff'] = ParameterValue(
            max_stereo_time_diff, value_type=float)
        node_parameters['max_image_pair_buffer'] = ParameterValue(
            max_image_pair_buffer, value_type=int)

    actions.append(
        Node(
            package='orbslam3',
            executable=executable,
            name='orbslam3',
            output='screen',
            # Empty by default.  A diagnostic invocation can supply e.g.
            # ``debug_prefix:=\"gdb -q -ex run --args\"`` without changing
            # the normal experiment launch path.
            prefix=debug_prefix or None,
            arguments=node_args,
            remappings=remaps,
            parameters=[node_parameters],
        )
    )

    if iss_alignment == 'true' and mode in ('rgbd', 'stereo', 'stereo-inertial'):
        alignment_prefix = '/orbslam3_rgbd' if mode == 'rgbd' else '/orbslam3'
        actions.append(
            Node(
                package='slam_iss_alignment',
                executable='slam_iss_alignment.py',
                name='orbslam3_iss_alignment',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time == 'true',
                    'path_topic': '/orbslam3/path',
                    'map_frame_id': map_frame_id,
                    'output_prefix': alignment_prefix,
                    'tf_cache_time': ParameterValue(
                        alignment_tf_cache_time, value_type=float),
                    'realign_on_path_reset': realign_on_path_reset == 'true',
                    'publish_ib2_odom_tf': publish_ib2_odom_tf == 'true',
                    'ib2_odom_topic': ib2_odom_topic,
                    'ib2_child_frame_id': ib2_child_frame_id,
                }],
            )
        )

    if rviz_enabled == 'true':
        rviz_config = os.path.join(pkg_share, 'rviz', 'orbslam3.rviz')
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='orbslam3_rviz2',
                output='screen',
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': use_sim_time == 'true'}],
            )
        )

    if map_gui == 'true':
        actions.append(
            Node(
                package='orbslam3',
                executable='map_saver_gui.py',
                name='orbslam3_map_saver_gui',
                output='screen',
                parameters=[{
                    'map_dir': os.path.abspath(os.path.expanduser(map_dir)),
                    'map_name': map_name,
                }],
            )
        )

    return actions


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'mode',
            default_value='stereo',
            description="SLAM mode: 'mono', 'rgbd', 'stereo', or 'stereo-inertial'.",
        ),
        DeclareLaunchArgument(
            'debug_prefix',
            default_value='',
            description=(
                'Optional executable prefix for diagnostics only; leave empty '
                'for normal experiments. Example: gdb -q -ex run --args'
            ),
        ),
        DeclareLaunchArgument(
            'vocabulary_file',
            default_value=DEFAULT_VOCABULARY_FILE,
            description='Absolute path to the ORB vocabulary file.',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value='',
            description=(
                'Settings YAML: an absolute path, or a file name under the '
                "package's config/ directory. If omitted, a default is chosen "
                'per mode (mono: config/mono.yaml, stereo: config/stereo.yaml, '
                'stereo-inertial: config/stereo_imu.yaml).'
            ),
        ),
        DeclareLaunchArgument(
            'rectify',
            default_value='false',
            description="'true'/'false'. Used by 'stereo' and 'stereo-inertial' modes.",
        ),
        DeclareLaunchArgument(
            'equalize',
            default_value='false',
            description="'true'/'false'. Used by 'stereo-inertial' mode only.",
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description="'true'/'false'.",
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description="'true'/'false'. Launch RViz2 with the bundled config.",
        ),
        DeclareLaunchArgument(
            'map_gui',
            default_value='true',
            description="'true'/'false'. Show the map saver window (calls /orbslam3/save_map).",
        ),
        DeclareLaunchArgument(
            'map_dir',
            default_value=DEFAULT_MAP_DIR,
            description='Initial folder for saved maps (<name>.osa + <name>.yaml).',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description='Initial map name in the saver window (empty: map_YYYYmmdd_HHMMSS).',
        ),
        DeclareLaunchArgument(
            'localization_only',
            default_value='false',
            description=(
                "'true'/'false'. Localize in the map loaded by config_file "
                "(System.LoadAtlasFromFile) without modifying it. "
                "'stereo'/'stereo-inertial' only; see orbslam3_localization.launch.py."
            ),
        ),
        DeclareLaunchArgument(
            'map_frame_id',
            default_value='map',
            description='Frame ID for SLAM output. Use orbslam3_map with ISS alignment.',
        ),
        DeclareLaunchArgument(
            'iss_alignment',
            default_value='false',
            description='Align the SLAM map to simulator truth and publish comparison paths.',
        ),
        DeclareLaunchArgument(
            'alignment_tf_cache_time',
            default_value='10.0',
            description='TF cache length [s] used by the iss_body alignment node.',
        ),
        DeclareLaunchArgument(
            'realign_on_path_reset',
            default_value='false',
            description=(
                "'false' locks the initial truth alignment for the full run. "
                "Use 'true' only for legacy visualization, not evaluation."
            ),
        ),
        DeclareLaunchArgument(
            'max_stereo_time_diff',
            default_value='0.02',
            description='Maximum left/right image timestamp difference [s] for stereo-inertial pairing.',
        ),
        DeclareLaunchArgument(
            'max_image_pair_buffer',
            default_value='5',
            description='Maximum queued stereo pairs; use a larger value for offline bag replay.',
        ),
        DeclareLaunchArgument(
            'publish_ib2_odom_tf',
            default_value='false',
            description="'true'/'false'. Publish aligned body odometry and dynamic TF.",
        ),
        DeclareLaunchArgument(
            'ib2_odom_topic',
            default_value='/ib2/odom',
            description='Topic for aligned Int-Ball2 body odometry.',
        ),
        DeclareLaunchArgument(
            'ib2_child_frame_id',
            default_value='ib2_slam',
            description='Child frame for the aligned Int-Ball2 body pose TF.',
        ),
        DeclareLaunchArgument('camera_topic', default_value='/camera_main/image_raw',
                               description="Input image topic for 'mono' mode."),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera_main/camera_info',
                               description="CameraInfo topic for 'mono' mode (checked "
                                           "against the settings YAML at start-up)."),
        DeclareLaunchArgument('rgb_topic', default_value='camera/rgb',
                               description="RGB input topic for 'rgbd' mode."),
        DeclareLaunchArgument('depth_topic', default_value='camera/depth',
                               description="Depth input topic for 'rgbd' mode."),
        DeclareLaunchArgument('left_topic', default_value='/camera_right/image_raw',
                               description="Left image topic for 'stereo'/'stereo-inertial' "
                                           "(Int-Ball2: cameraR is physically the left camera)."),
        DeclareLaunchArgument('right_topic', default_value='/camera_left/image_raw',
                               description="Right image topic for 'stereo'/'stereo-inertial'."),
        DeclareLaunchArgument('imu_topic', default_value='/imu/imu',
                               description="IMU topic for 'stereo-inertial' mode."),
        DeclareLaunchArgument(
            'imu_msg_type',
            default_value='sensor_msgs',
            description=(
                "'sensor_msgs' or 'ib2'. With 'ib2', imu_topic is ib2_msgs/IMU "
                "and is relayed to sensor_msgs/Imu on /orbslam3/imu "
                "('stereo-inertial' mode only)."
            ),
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
