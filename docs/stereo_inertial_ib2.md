# Int-Ball2 シミュレータで stereo-inertial モードを起動する手順

`config/stereo.yaml`（stereo モード）で動作しているカメラ設定に、Int-Ball2 の IMU (`/imu/imu`, `ib2_msgs/msg/IMU`) を加えて ORB-SLAM3 の `stereo-inertial` モードを起動するまでの手順。

## 0. 前提・背景

| 項目 | 内容 |
| --- | --- |
| 左右画像 | `/camera_right/image_raw`, `/camera_left/image_raw`（rgb8, 800x800, 約25–30Hz） |
| カメラ情報 | `/camera_right/camera_info`, `/camera_left/camera_info`（fx=fy=476.703, cx=cy=400.5, 歪みなし） |
| IMU | `/imu/imu`（`ib2_msgs/msg/IMU`, 約93Hz, シミュレーション時刻） |

注意点は 3 つ。

1. **メッセージ型の不一致**: stereo-inertial ノードは `sensor_msgs/msg/Imu` を購読するが、Int-Ball2 は独自型 `ib2_msgs/msg/IMU` を出す。
   → 変換ノード `scripts/ib2_imu_relay.py` を挟む（launch 引数 `imu_msg_type:=ib2` で自動起動）。
2. **左右の入れ替え**: カメラは機体 +Y 方向を向いており、画像上で右が機体 +X。`cameraR_link`（`/camera_right`）の方が物理的に**左**カメラなので、stereo モードと同様に `left_topic:=/camera_right/image_raw`, `right_topic:=/camera_left/image_raw` とする。
3. **微小重力**: ISS 環境のため加速度はほぼ 0 m/s²。ORB-SLAM3 は重力 9.81 m/s² を前提に IMU 初期化を行う（`~/ORB_SLAM3/include/ImuTypes.h` の `GRAVITY_VALUE`）。→ 「6. トラブルシューティング」参照。

## 1. トピックの確認

```bash
ros2 topic info /imu/imu                 # Type: ib2_msgs/msg/IMU
ros2 topic echo /imu/imu --once          # stamp, acc_x..z, gyro_x..z, temperature
ros2 topic hz /imu/imu                   # 約93Hz
ros2 topic info -v /imu/imu              # Publisher QoS: RELIABLE / VOLATILE
ros2 topic echo /camera_left/camera_info --once
ros2 topic hz /camera_left/image_raw     # 約25Hz
```

`ib2_msgs/msg/IMU` の定義:

```
builtin_interfaces/Time stamp
float32 acc_x, acc_y, acc_z
float32 gyro_x, gyro_y, gyro_z
float32 temperature
```

## 2. カメラ–IMU 外部パラメータ (Tbc) の求め方

```bash
ros2 topic echo /tf_static --once
ros2 run tf2_ros tf2_echo imu_link cameraR_link
```

確認結果:

- `body → imu_link` : 恒等変換（IMU 座標系 = 機体座標系）
- `body → cameraR_link` : t = (-0.025, 0.14, 0.0), yaw +90°
- `body → cameraL_link` : t = ( 0.025, 0.14, 0.0), yaw +90°（基線長 0.05 m → `Camera.bf = 0.05 × 476.703 = 23.835`）

`cameraR_link` は ROS のリンク座標系（x 前方）なので、光学座標系（x 右, y 下, z 前方）へ変換すると、左カメラの光学軸は機体座標で

- x_c = +X_b, y_c = −Z_b, z_c = +Y_b

よって ORB-SLAM3 の `Tbc`（左カメラ → IMU）は

```
[ 1  0  0  -0.025 ]
[ 0  0  1   0.14  ]
[ 0 -1  0   0.0   ]
[ 0  0  0   1     ]
```

## 3. 設定ファイル `config/stereo_imu.yaml`

`config/stereo.yaml` の Camera / ThDepth / ORB / Viewer ブロックをそのまま使い、以下を追加したもの。

```yaml
Tbc: !!opencv-matrix
   rows: 4
   cols: 4
   dt: f
   data: [1.0, 0.0, 0.0, -0.025,
          0.0, 0.0, 1.0,  0.14,
          0.0, -1.0, 0.0, 0.0,
          0.0, 0.0, 0.0,  1.0]

InsertKFsWhenLost: 0

IMU.NoiseGyro: 1e-3 # rad/s^0.5
IMU.NoiseAcc: 1e-2 # m/s^1.5
IMU.GyroWalk: 1e-6 # rad/s^1.5
IMU.AccWalk: 1e-4 # m/s^2.5
IMU.Frequency: 93
```

IMU ノイズは静止時の実測（加速度 σ≈0.005 m/s², 角速度 σ≈0.004 rad/s @93Hz）から見て余裕のある値（RealSense_D435i 設定と同じ）にしている。

## 4. 変換ノードと launch の変更点

- `scripts/ib2_imu_relay.py` : `imu_in`(ib2_msgs/IMU) → `imu_out`(sensor_msgs/Imu)。`header.stamp = stamp`, `frame_id = imu_link`, `orientation_covariance[0] = -1`（姿勢なし）。
- `CMakeLists.txt` : `install(PROGRAMS scripts/ib2_imu_relay.py ...)`
- `package.xml` : `exec_depend` に `rclpy`, `ib2_msgs`
- `launch/orbslam3.launch.py` : 引数 `imu_msg_type`（`sensor_msgs` / `ib2`, 既定 `sensor_msgs`）。`ib2` の場合は relay を起動し、`imu_topic` → `/orbslam3/imu` に変換して SLAM ノードへ渡す。

## 5. ビルドと起動

```bash
cd ~/colcon_ws
colcon build --packages-select orbslam3
source install/setup.bash

ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial
```

launch の既定値は Int-Ball2 シミュレータ向け（`vocabulary_file:=~/ORB_SLAM3/Vocabulary/ORBvoc.txt`、`config_file` は mode に応じて `config/stereo.yaml` / `config/stereo_imu.yaml`、`rectify:=false equalize:=false use_sim_time:=true`、`left_topic:=/camera_right/image_raw right_topic:=/camera_left/image_raw`、`imu_topic:=/imu/imu imu_msg_type:=ib2`、`rviz:=true`）。`mode` の既定値は `stereo`。必要な引数だけ上書きする（例: `rviz:=false`）。

### 起動確認

```bash
ros2 topic hz /orbslam3/imu              # 約85–93Hz
ros2 topic echo /orbslam3/imu --once     # frame_id: imu_link, 値が /imu/imu と一致
ros2 topic hz /orbslam3/current_frame    # 約20Hz
ros2 topic hz /orbslam3/map_points
```

ログに次が出ていれば設定は読めている:

```
Left camera to Imu Transform (Tbc):
[1, 0, 0, -0.025;
 0, 0, 1, 0.14;
 0, -1, 0, 0;
 0, 0, 0, 1]
IMU frequency: 93 Hz
...
New Map created with ~580 points
```

## 5.1 自己位置推定（odom）の出力と計測

stereo / stereo-inertial ノードは、トラッキングが OK のフレームごとに次を publish する（共通実装 `Visualization::PublishOdometry`）。

| トピック | 型 | 内容 |
| --- | --- | --- |
| `/orbslam3/odom` | `nav_msgs/Odometry` | 左カメラ（光学座標系）の姿勢。frame `map` = アクティブマップの原点カメラ、child `camera` |
| `/orbslam3/path` | `nav_msgs/Path` | 上記の軌跡。マップのリセット／新マップで消去（RViz の Path 表示） |

stereo-inertial では点群と同じく原点キーフレーム基準に直しているので、IMU 初期化でマップが回転しても軌跡は回転しない。stereo ノードは従来の `/stereo_slam/odom`・`/stereo_slam/path` も引き続き出す。

シミュレータの真値（`/nav/true/navigation`、iss_body 座標系の機体姿勢）と比べるには、launch 起動中に別端末で:

```bash
ros2 run orbslam3 odom_eval.py
# パラメータ: csv_path（既定 ~/orbslam3_odom_eval.csv）, tbc（既定 = stereo_imu.yaml の Tbc）,
#             max_time_diff（真値との時刻対応, 既定 0.02 s）, report_period（既定 5 s）
```

`/orbslam3/path` の各姿勢を Tbc で機体の運動に直し、マップ（セグメント）ごとに最初の姿勢で真値に位置合わせして、位置誤差 [m]・姿勢誤差 [deg] を CSV に書き、定期的に RMSE をログに出す。path の点数が減ったらマップのリセットとみなして新しいセグメントにする。

## 6. トラブルシューティング

### 6.1 `big time difference` が大量に出る／フレームがほとんど処理されない（修正済み）

シミュレータの左右カメラは同期しておらず、左右のタイムスタンプが常に約 13〜14 ms ずれている（フレーム周期は約 33 ms）。旧実装は左右とも最新 1 枚しか保持せず、左右の時刻差 10 ms 以内のときだけ処理していたため、対がほぼ組めず、sleep なしで空回りしてこのメッセージを出し続けていた。

現在は stereo モードと同じ `message_filters` の ApproximateTime 同期（キュー 10）で対を作る。左右の時刻差の上限はノードのパラメータ `max_stereo_time_diff`（既定 0.02 s）。対はキュー（最大 5）に入れ、IMU が画像時刻まで届いたものから順に処理する。待機中は 1 ms ずつスリープする。

### 6.2 IMU 初期化で点群（マップ）が任意の向きに回転する（微小重力の影響）

ORB-SLAM3 は IMU 初期化時（キーフレーム 10 枚・1 秒以上）に、キーフレーム間の速度変化の和から重力方向を推定し、マップ全体をその方向（`Rwg`）へ回転させる（`LocalMapping::InitializeIMU`）。ISS 環境では加速度がほぼ 0 なので、この方向は運動とノイズで決まり、初期化直後に ORB-SLAM3 の世界座標が stereo モードと異なる任意の向きになる。

ORB-SLAM3 本体は改変せず、ラッパー側で表示を補正している: stereo-inertial ノードは `/orbslam3/map_points` を、アクティブマップの原点キーフレーム（最初の左カメラ、間引かれない）のカメラ座標系で publish する（`Visualization::PublishMapPoints(..., anchor_to_origin_kf=true)`）。原点キーフレームはマップと一緒に回転するので、RViz の `map` は常に「最初の左カメラの光学座標系」となり、stereo モードと同じ向きで表示される。

※ 重力値は `~/ORB_SLAM3/include/ImuTypes.h` の `GRAVITY_VALUE=0.0`（元は 9.81、`ImuTypes.h.orig`）のまま運用している。9.81 だと、加速度ほぼ 0 の計測と合わず、IMU 初期化直後にマップのリセット（`IMU is not or recently initialized. Reseting active map...`）を繰り返すと考えられる。

### 6.3 `RESETING FRAME!!!`

ORB-SLAM3 の通常ログ。IMU 初期化後、最後のリローカライズ（起動時は 0）から `Camera.fps` フレーム目に IMU バイアスを再設定したことを示す。エラーではない。

### 6.4 Ctrl-C で stereo-inertial プロセスが終了しない（修正済み）

旧実装では同期スレッドが `while(1)` の無限ループで、デストラクタがそれを `join()` するため終了しなかった。現在は `running_` フラグと `rclcpp::ok()` でループを抜けるので、Ctrl-C で終了し `KeyFrameTrajectory.txt` も保存される。

### 6.5 `Not enough motion for initializing. Reseting...` でマップのリセットを繰り返す

ORB-SLAM3 本体の仕様。IMU 初期化の後、動いている時間の合計が 10 秒に達するまで（VIBA 2 完了まで）の間に、直近 2 区間のキーフレーム間の移動量が 2 cm 未満になると、マップをリセットする（`LocalMapping::Run`）。キーフレームは最大 0.5 秒ごとに入るので、およそ 2〜4 cm/s 未満の低速移動・ホバリング・その場回転ではこの条件に当たる。

Int-Ball2 は低速（`move_relative -x 0.3` で約 8〜12 秒）なので、起動直後は並進を大きく連続して与える。実測では次の手順で `end VIBA 2` まで進み、以後は静止してもリセットされなかった。

```bash
ros2 run intball2_programs move_relative -x 1.0
ros2 run intball2_programs move_relative -x -1.0
ros2 run intball2_programs move_relative -x 1.0
```

ヨー回転のみや 0.3 m 程度の移動を間隔を空けて与えた場合は、約 6 秒ごとにリセットを繰り返した。

### 6.6 `not enough acceleration` が出続けてマップが作られない（修正済み）

stereo-inertial の初期化（`Tracking::StereoInitialization`）は、最初の 2 フレームで IMU の平均加速度の差が 0.5 m/s² 以上になるまでマップを作らない。微小重力では加速度がほぼ 0 なので、この条件はまず満たされない（以前は、時刻の飛びによるリセットの後などに偶然通過していた）。

`config/stereo_imu.yaml` に `IMU.fastInit: 1` を設定し、このチェックを省略している（起動ログに `Fast IMU initialization. Acceleration is not checked` が出る）。ORB-SLAM3 本体は改変していない。
