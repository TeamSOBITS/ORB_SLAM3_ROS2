# ORB_SLAM3_ROS2

[日本語](README.md) | [English](README_en.md)

An ORB-SLAM3 wrapper for ROS 2 Humble. Set the method and input topics in the launch file. It publishes map points, tracked images, odometry, and paths.

![Map points and trajectory in RViz2](<Screenshot from 2026-09-28 09-53-17.png>)

## Contents

- [Package layout](#package-layout)
- [Requirements](#requirements)
- [Installation](#installation)
- [Launching SLAM](#launching-slam)
- [Input and output topics](#input-and-output-topics)
- [Saving and loading a map](#saving-and-loading-a-map)
- [Using Int-Ball2](#using-int-ball2)
- [Troubleshooting](#troubleshooting)

### Package layout

```text
ORB_SLAM3_ROS2/                 # Repository root; the ROS 2 package is named orbslam3
├── launch/                     # SLAM method, input topics, and localization launch files
│   ├── orbslam3.launch.py
│   └── orbslam3_localization.launch.py
├── config/                     # Camera and IMU settings YAML files
│   ├── mono.yaml
│   ├── stereo.yaml
│   ├── stereo_imu.yaml
│   └── ...                     # Sensor- and dataset-specific settings
├── src/                        # mono, stereo, rgbd, and stereo-inertial node implementations
├── include/                    # Headers for shared code
├── scripts/                    # IMU relay, map saving GUI, and pose evaluation
├── srv/SaveMap.srv             # Map saving service definition
├── rviz/orbslam3.rviz          # RViz2 display configuration
├── map/                        # Saved map location
├── docs/                       # Int-Ball2 notes
├── CMakeModules/               # Dependency detection for the build
├── install.sh                  # Installs ROS 2 dependencies
├── CMakeLists.txt              # Build and install configuration
└── package.xml                 # ROS 2 package metadata
```

## Requirements

| Item | Supported environment |
| --- | --- |
| OS | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| ORB-SLAM3 core | The `main` branch of [TeamSOBITS/ORB_SLAM3](https://github.com/TeamSOBITS/ORB_SLAM3) |

This wrapper requires two APIs added to the core above. Upstream ORB-SLAM3 alone cannot build it. Provide a YAML file calibrated for your sensors.

## Installation

Build the [ORB-SLAM3 core](https://github.com/TeamSOBITS/ORB_SLAM3/blob/main/README_en.md) first. This wrapper needs the shared library and `ORBvoc.txt`.

Source ROS 2 Humble.

```bash
source /opt/ros/humble/setup.bash
```

Go to the workspace source directory.

```bash
cd ~/colcon_ws/src
```

Clone the wrapper.

```bash
git clone https://github.com/TeamSOBITS/ORB_SLAM3_ROS2.git ORB_SLAM3_ROS2
```

Enter the cloned directory.

```bash
cd ORB_SLAM3_ROS2
```

Install the ROS 2 dependencies.

```bash
bash install.sh
```

Return to the workspace.

```bash
cd ~/colcon_ws
```

Build the wrapper.

```bash
colcon build --symlink-install
```

Source the built workspace.

```bash
source install/setup.bash
```

If the core is outside `~/ORB_SLAM3`, pass `-DORB_SLAM3_ROOT_DIR=<core-path>` when building.

If Sophus headers are missing, go to the core's build directory.

```bash
cd ~/ORB_SLAM3/Thirdparty/Sophus/build
```

Install the bundled Sophus.

```bash
sudo make install
```

## Launching SLAM

In [orbslam3.launch.py](launch/orbslam3.launch.py), set `mode`, file paths, and input topics. Use actual sensor calibration in the YAML file.

Launch the selected SLAM method.

```bash
ros2 launch orbslam3 orbslam3.launch.py
```

| Method | `mode` | Description |
| --- | --- | --- |
| Monocular | `mono` | Runs SLAM with one camera image stream |
| Stereo | `stereo` | Estimates depth from left and right camera images |
| RGB-D | `rgbd` | Uses color and depth images |
| Stereo + IMU | `stereo-inertial` | Combines stereo images with IMU measurements |

Set `config_file` to an absolute path or a name under `config/`. The defaults are below; adapt them to your sensor.

| `mode` | Default `config_file` |
| --- | --- |
| `mono` | `config/mono.yaml` |
| `stereo` | `config/stereo.yaml` |
| `rgbd` | `config/rgb-d/RealSense_D435i.yaml` |
| `stereo-inertial` | `config/stereo_imu.yaml` |

| Main argument | Purpose | Default |
| --- | --- | --- |
| `vocabulary_file` | ORB vocabulary path | `~/ORB_SLAM3/Vocabulary/ORBvoc.txt` |
| `rectify` | Rectify stereo images | `false` |
| `equalize` | Apply CLAHE in stereo-inertial mode | `false` |
| `use_sim_time` | Use `/clock` | `false` |
| `rviz` | Start RViz2 | `true` |
| `map_gui` | Start the map saving GUI | `true` |
| `map_frame_id` | Map frame name | `map` |
| `imu_msg_type` | `sensor_msgs` or `ib2` | `sensor_msgs` |
| `iss_alignment` | Start the Int-Ball2 truth alignment node | `false` |

Set `rviz` and `map_gui` to `false` for headless use. Set `use_sim_time` to `true` when using `/clock`.

## Input and output topics

Images use `sensor_msgs/msg/Image`, monocular camera info uses `CameraInfo`, and standard IMU data uses `Imu`. Match timestamps and calibration to the sensor.

| Output topic | Type | Description |
| --- | --- | --- |
| `/orbslam3/map_points` | `sensor_msgs/msg/PointCloud2` | Active map points |
| `/orbslam3/current_frame` | `sensor_msgs/msg/Image` | Image used for tracking |
| `/orbslam3/odom` | `nav_msgs/msg/Odometry` | Camera pose while tracking |
| `/orbslam3/path` | `nav_msgs/msg/Path` | Camera trajectory |

## Saving and loading a map

Use **Save** in the GUI or call `/orbslam3/save_map`. Set the location with `map_dir` and `map_name`. This creates a `.osa` map and a `.yaml` settings copy.

To change the save location, edit the `map_dir` default in `orbslam3.launch.py`.

Saved-map localization supports `stereo` and `stereo-inertial`. Use the original method and set `map_file` to a map name or file path.

Set `mode`, `map_dir`, and `map_file` in the [localization launch file](launch/orbslam3_localization.launch.py). Set input topics in `orbslam3.launch.py`.

Launch localization with the saved map.

```bash
ros2 launch orbslam3 orbslam3_localization.launch.py
```

## Using Int-Ball2

Some bundled settings and topic defaults target Int-Ball2. Its `cameraR_link` is physically on the left, so use these stereo inputs:

| Stereo input | Topic |
| --- | --- |
| Left | `/camera_right/image_raw` |
| Right | `/camera_left/image_raw` |

Set these defaults in `orbslam3.launch.py` for stereo + IMU. The IMU relay requires `ib2_msgs`.

| Setting | Value |
| --- | --- |
| `mode` | `stereo-inertial` |
| `imu_topic` | `/imu/imu` |
| `imu_msg_type` | `ib2` |
| `use_sim_time` | `true` |

Truth alignment requires `iss_alignment=true` and `slam_iss_alignment`. See the [Int-Ball2 notes](docs/stereo_inertial_ib2.md).

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `ORB-SLAM3 library not found` | Build the core and set `ORB_SLAM3_ROOT_DIR` |
| `vocabulary_file not found` | Confirm `Vocabulary/ORBvoc.txt` was extracted |
| `config_file not found` | Check the YAML path and file name |
| `camera_info ... does not match settings` | Match the monocular YAML to the `CameraInfo` intrinsic parameters |
| No map or trajectory in RViz2 | Check the input topics, timestamps, tracking state, and RViz2 Fixed Frame |

## Credits

Based on [zang09/ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2). The SLAM core originates from [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3).
