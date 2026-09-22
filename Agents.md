# ORB-SLAM3 ROS 2 統合 launch と RViz2 可視化

## Summary

- `ros2 launch orbslam3 orbslam3.launch.py` で `mono`、`rgbd`、`stereo`、`stereo-inertial` を `mode` 引数で選択できるようにする。
- `vocabulary_file` は必須、`config_file` は任意上書きとし、未指定時は mode 別の RealSense 向け YAML を選ぶ（`stereo` は追加済みの `config/stereo.yaml`）。
- RViz2 を既定で起動し、Pangolin Map Viewer は全モードで無効化する。

## Key Changes

- `launch/orbslam3.launch.py` を追加する。
  - 引数: `mode`、`vocabulary_file`、`config_file`、`rectify`、`equalize`、`use_sim_time`、`rviz`、各入力トピック（`camera`、`rgb`、`depth`、`left`、`right`、`imu`）。
  - mode に応じて実行ファイルと既定 YAML を選択し、入力トピックを既存ノードの購読名へ remap する。
  - 不正な mode、存在しない Vocabulary/YAML パスは起動前に明確なエラーにする。
  - `stereo` の目標コマンドは次と等価にする。

    ```bash
    ros2 launch orbslam3 orbslam3.launch.py \\
      mode:=stereo \\
      vocabulary_file:=$HOME/ORB_SLAM3/Vocabulary/ORBvoc.txt \\
      config_file:=$HOME/colcon_ws/src/ORB_SLAM3_ROS2/config/stereo.yaml \\
      rectify:=false \\
      use_sim_time:=true \\
      left_topic:=/camera_right/image_raw \\
      right_topic:=/camera_left/image_raw
    ```

- 全4ノードに共通の ROS 可視化出力を追加する。
  - `/orbslam3/map_points`: `map` frame の `sensor_msgs/PointCloud2`。Pangolin の Map Viewer と同じアクティブマップ全 MapPoint を出す。
  - `/orbslam3/current_frame`: `sensor_msgs/Image`。SLAM に渡す直前の画像を出す。stereo / stereo-inertial は rectify・equalize 後の左画像、RGB-D は RGB、mono は入力画像とする。
  - 共通実装にまとめ、既存 stereo の `/stereo_slam/points` は上記の共通トピック・地図座標系の仕様へ置き換える。既存の odom/path 出力は維持する。

- ORB-SLAM3 本体に、スレッド安全にアクティブマップの全 `MapPoint` のスナップショットを返す公開 API を追加する。
  - ROS ラッパーはこの API で取得した有効な世界座標の点のみを PointCloud2 化する。
  - ORB-SLAM3 ライブラリを再ビルドし、ラッパーが新 API とリンクする。

- 各実行ファイルで ORB-SLAM3 の Pangolin visualization を `false` に設定する。
  - stereo-inertial は launch から常に `equalize` 引数を渡し、既存の省略時引数処理に依存しない。

- `rviz/orbslam3.rviz` を追加する。
  - Fixed Frame は `map`。
  - `/orbslam3/map_points` を PointCloud2 表示、`/orbslam3/current_frame` を Image 表示する。
  - launch の `rviz:=false` で RViz2 を抑止できる。

- CMake / package 定義を更新する。
  - 共通可視化コードを全実行ファイルへリンクする。
  - `launch`、`rviz`、`config` を package share に install する。
  - launch、launch_ros、rviz2 の実行時依存を宣言する。
  - 既存の未コミット stereo 可視化変更は破棄せず、この共通仕様に統合する。

## Test Plan

- `colcon build --packages-select orbslam3` が成功すること。
- 各 mode で launch が正しい実行ファイル、既定 YAML、トピック remap を選択すること。
- 提示された stereo 相当 launch で、`use_sim_time` と左右画像 remap がノードに反映されること。
- 各 mode で `/orbslam3/current_frame` が追跡入力画像を publish し、`/orbslam3/map_points` が `map` frame の全有効 MapPoint を publish すること。
- RViz2 が自動起動し、PointCloud2 と Image の両方を表示できること。`rviz:=false` では起動しないこと。
- 無効な mode、Vocabulary パス、YAML パスで説明的に失敗すること。

## Assumptions

- 実行対象パッケージ名は現在の `orbslam3` とする。
- Vocabulary はパッケージ内に未展開のため、絶対パスの `vocabulary_file` を毎回指定する。
- RViz の地図は単色 PointCloud2 とし、Pangolin の全 MapPoint 範囲を再現する。カメラ姿勢・軌跡表示は今回の必須 RViz 構成には含めない。
