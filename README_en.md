# ORB_SLAM3_ROS2

[日本語](README.md) | [English](README_en.md)

A ROS 2 Humble wrapper for ORB-SLAM3. One launch file selects monocular, stereo, RGB-D, or stereo-inertial SLAM and accepts the input topic names as launch arguments. The package publishes map points, the tracked image, camera odometry, and the camera path.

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

This wrapper uses `System::GetAllMapPoints()` and `System::SaveMap()` from the fork above. The unmodified upstream ORB-SLAM3 library cannot build this package. Provide a settings YAML calibrated for your camera, stereo baseline, and IMU.

## Installation

First, build the core using the [ORB-SLAM3 core README](https://github.com/TeamSOBITS/ORB_SLAM3/blob/main/README_en.md). Confirm that `lib/libORB_SLAM3.so` and `Vocabulary/ORBvoc.txt` exist.

Source ROS 2 Humble and clone the wrapper.

```bash
cd ~/colcon_ws/src
```
```bash
git clone https://github.com/TeamSOBITS/ORB_SLAM_ROS2.git ORB_SLAM3_ROS2
```
```bash
cd ORB_SLAM3_ROS2
bash install.sh
```
```bash
cd ~/colcon_ws
colcon build --symlink-install
```
```bash
source install/setup.bash
```

The CMake argument can be omitted when the core is in `~/ORB_SLAM3`. Otherwise, set `ORB_SLAM3_ROOT_DIR` to its location.

If the build cannot find `sophus/se3.hpp`, install the bundled Sophus library and rebuild the wrapper.

```bash
cd ~/ORB_SLAM3/Thirdparty/Sophus/build
sudo make install
```

## Launching SLAM

Before launching, edit the default values for `mode`, `vocabulary_file`, `config_file`, and the input topics used by your method in [orbslam3.launch.py](launch/orbslam3.launch.py). Set the sensor YAML to match your camera and IMU calibration.

```bash
ros2 launch orbslam3 orbslam3.launch.py
```

| Method | `mode` | Description |
| --- | --- | --- |
| Monocular | `mono` | Runs SLAM with one camera image stream |
| Stereo | `stereo` | Estimates depth from left and right camera images |
| RGB-D | `rgbd` | Uses color and depth images |
| Stereo + IMU | `stereo-inertial` | Combines stereo images with IMU measurements |

`config_file` accepts an absolute path or a file name under the package's `config/` directory. When omitted, the defaults are `config/mono.yaml`, `config/stereo.yaml`, `config/rgb-d/RealSense_D435i.yaml`, and `config/stereo_imu.yaml` for the four methods, respectively. These YAML files are not universal camera calibrations.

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

Other defaults can also be edited in the launch file. Set `rviz` and `map_gui` to `false` for headless operation, or set `use_sim_time` to `true` when consuming a simulator or rosbag `/clock`.

## Input and output topics

Image inputs use `sensor_msgs/msg/Image`. Monocular camera information uses `sensor_msgs/msg/CameraInfo`. The standard stereo-inertial IMU input uses `sensor_msgs/msg/Imu`. Image timestamps and calibration settings must match the sensor data.

| Output topic | Type | Description |
| --- | --- | --- |
| `/orbslam3/map_points` | `sensor_msgs/msg/PointCloud2` | Active map points |
| `/orbslam3/current_frame` | `sensor_msgs/msg/Image` | Image used for tracking |
| `/orbslam3/odom` | `nav_msgs/msg/Odometry` | Camera pose while tracking |
| `/orbslam3/path` | `nav_msgs/msg/Path` | Camera trajectory |

## Saving and loading a map

Press **Save** in the map saving GUI started by the launch file, or call `/orbslam3/save_map`. Set the directory with `map_dir` and the initial name with `map_name`. Saving creates a `.osa` atlas and a `.yaml` copy of the launch settings.

To change the save location, edit the `map_dir` default in `orbslam3.launch.py`.

Localization with a saved map supports `stereo` and `stereo-inertial`. Use the same method used to save the map. `map_file` accepts a map name or a path to its `.yaml` or `.osa` file.

Before localizing, edit the `mode`, `map_dir`, and `map_file` defaults in [orbslam3_localization.launch.py](launch/orbslam3_localization.launch.py). Set the input topic defaults in `orbslam3.launch.py`.

```bash
ros2 launch orbslam3 orbslam3_localization.launch.py
```

## Using Int-Ball2

The bundled `mono.yaml`, `stereo.yaml`, and `stereo_imu.yaml` files, as well as some default topic names, target the Int-Ball2 simulator. Its `cameraR_link` is physically the left camera, so the left input is `/camera_right/image_raw` and the right input is `/camera_left/image_raw`.

For stereo-inertial SLAM, set the defaults in `orbslam3.launch.py`: `mode` to `stereo-inertial`, `imu_topic` to `/imu/imu`, `imu_msg_type` to `ib2`, and `use_sim_time` to `true`. The IMU relay requires `ib2_msgs`. For truth alignment, set `iss_alignment` to `true` and install the separate `slam_iss_alignment` package. See the [Int-Ball2 stereo-inertial notes](docs/stereo_inertial_ib2.md).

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
