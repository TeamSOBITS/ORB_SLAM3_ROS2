# ORB-SLAM3 Stereo+IMU / GSORB-SLAM RGB-D 再実験手順

## 1. 目的

Int-Ball2 シミュレータの同一飛行に対し、次の二つの構成が**連続した自己位置推定軌跡**を出力できることを確認し、共通のシミュレータ真値と重ねて描画する。

|構成|入力|
|---|---|
|ORB-SLAM3|800×800 ステレオ画像 + IMU（Stereo+IMU）|
|GSORB-SLAM|800×800 ステレオ画像から生成する 200×200 RGB-D（IMUなし）|

これは各構成の真値誤差を確認する試験であり、方式間の勝敗を決める試験ではない。詳細な評価指標は [既存の評価手順](orbslam3_stereo_imu_gsorb_rgbd_gnc_evaluation_procedure.md) と [slam_evaluation_metrics.md](../slam_evaluation_metrics.md) に従う。

## 2. 成立条件

両方式の軌跡を同一条件で描画するため、次を必ず守る。

1. シミュレータ飛行は一度だけ行い、raw センサ・TF・GNC 指令を共通入力 bag に記録する。
2. ORB-SLAM3 と GSORB-SLAM は同時実行せず、共通入力 bag を各方式ごとに単独再生する。
3. 再生速度は両方式で同じ `0.20` とする。処理が追いつかなければ、両方式とも同じ値（例: `0.10`）で再試行する。
4. 真値は、共通入力 bag の `/tf` に記録された `iss_body <- body` を一度だけ抽出する。
5. 軌跡図の赤線はこの共通真値、青線は ORB-SLAM3、橙線は GSORB-SLAM とする。
6. 初回の整列後に tracking lost・reset が発生した run、または移動区間を連続してカバーしない run は無効とする。

```text
GNC 飛行（1回）
  └─ 共通入力 bag: stereo / IMU / TF 真値 / clock
       ├─ ORB-SLAM3 を単独再生・記録
       └─ GSORB-SLAM を単独再生・記録
                 │
                 └─ 共通 TF 真値で同一軌跡図を作成
```

## 3. 事前準備

この手順で使う `--truth-bag` と日本語グラフ生成を有効にするため、使用者がビルドする。

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select slam_iss_alignment orbslam3 gsorb_ros2 intball2_stereo \
  --symlink-install --parallel-workers 1
source install/setup.bash
```

結果の格納先と実験IDを決める。以降の `YYYYMMDD_HHMM` は実際の時刻へ置換する。

```bash
export EXP_ID=common_trajectory_rerun_YYYYMMDD_HHMM
export RESULT_ROOT=~/colcon_ws/src/ORB_SLAM3_ROS2/evaluation_results/${EXP_ID}
mkdir -p "${RESULT_ROOT}"
```

GNC は使用者側の端末で起動・設定する。

```bash
ros2 launch sobits_intball2_gnc gnc_bringup.launch.py
ros2 launch sobits_intball2_gnc guidance.launch.py

ros2 param set /guidance_node guidance.motion_profile fast
ros2 param set /guidance_node guidance.attitude_reference_mode face_travel
ros2 param set /guidance_node guidance.pre_align true
ros2 param set /guidance_node guidance.align_at_arrival true
```

設定値を必ず確認する。

```bash
ros2 param get /guidance_node guidance.motion_profile
ros2 param get /guidance_node guidance.attitude_reference_mode
ros2 param get /guidance_node guidance.pre_align
ros2 param get /guidance_node guidance.align_at_arrival
```

## 4. 共通入力 bag の記録

この段階では ORB-SLAM3、GSORB-SLAM、`intball2_stereo` は起動しない。

別端末で記録を開始する。

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 bag record -o "${RESULT_ROOT}/input_bag" \
  /clock /tf /tf_static \
  /camera_left/image_raw /camera_right/image_raw \
  /camera_left/camera_info /camera_right/camera_info \
  /imu/imu \
  /gnc/trajectory_setpoint /gnc/checkpoints /ctl/status
```

記録開始後、10 秒間静止する。次の地点を**一つずつ、到達完了を確認してから**送る。

```bash
ros2 run sobits_intball2_gnc move_to_client nav_entry
ros2 run sobits_intball2_gnc move_to_client inspection_entry_1
```

今回の短区間シナリオは `開始地点 → nav_entry → inspection_entry_1` で終了する。最後の到達後も 10 秒間静止し、bag 記録端末で `Ctrl+C` を押す。

記録を検査する。

```bash
ros2 bag info "${RESULT_ROOT}/input_bag"
```

`/clock`、`/tf`、`/tf_static`、左右画像、左右 CameraInfo、`/imu/imu` が存在することを確認する。`/tf` の中に `iss_body <- body` 真値が含まれることも確認する。

```bash
ros2 run tf2_ros tf2_echo iss_body body
```

## 5. 共通再生の原則

ライブのシミュレータ/GNC TF が再生 TF に混入しないよう、再生用端末では専用 Domain ID を使う。以下では `45` を使用する。ORB、GSORB、bag player、bag recorder は**同じ** Domain ID にする。

```bash
export ROS_DOMAIN_ID=45
export EXP_ID=common_trajectory_rerun_YYYYMMDD_HHMM
export RESULT_ROOT=~/colcon_ws/src/ORB_SLAM3_ROS2/evaluation_results/${EXP_ID}
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash
```

`EXP_ID` と `RESULT_ROOT` は terminal ごとに設定が必要である。以降の端末 A/B/C でも、上記の `export` 行を最初に実行する。

入力 bag にはすでに `/clock` が含まれる。そのため、以降の `ros2 bag play` に `--clock` を追加してはならない。二重の clock 発行は時刻の巻き戻り・TF 不整合の原因になる。

## 6. ORB-SLAM3 Stereo+IMU の単独再生

### 6.1 起動

端末 A で ORB-SLAM3 を起動する。`<duration_s>` は `ros2 bag info` の Duration より大きい秒数へ置換する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo-inertial use_sim_time:=true \
  rectify:=false equalize:=false \
  left_topic:=/camera_right/image_raw right_topic:=/camera_left/image_raw \
  imu_topic:=/imu/imu imu_msg_type:=ib2 \
  map_frame_id:=orbslam3_map \
  max_stereo_time_diff:=0.10 max_image_pair_buffer:=5000 \
  iss_alignment:=true alignment_tf_cache_time:=<duration_s> \
  rviz:=false map_gui:=false
```

`max_stereo_time_diff:=0.10` は現在の simulator bag の左右画像 stamp 差に対応する暫定値である。`max_image_pair_buffer:=5000` は bag 再生中に入力待ち行列から古い画像対を破棄しないために指定する。

### 6.2 出力記録と再生

端末 B で出力を記録する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 bag record -o "${RESULT_ROOT}/orbslam3_output_bag" \
  /orbslam3/path /orbslam3/odom /orbslam3/current_frame /orbslam3/imu \
  /orbslam3/aligned_body_path /orbslam3/ground_truth_path
```

端末 C で共通入力 bag を再生する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 bag play "${RESULT_ROOT}/input_bag" --rate 0.20 --disable-keyboard-controls
```

再生終了後、10 秒待機する。記録を `Ctrl+C` で停止し、その後 ORB-SLAM3 を `Ctrl+C` で停止する。ORB 起動ログに `bad imu`、`Not enough motion for initializing`、`Reset`、`New Map created` が複数回出ていないかを実験ノートへ記録する。

## 7. GSORB-SLAM RGB-D の単独再生

ORB-SLAM3 の node、recorder が完全に終了していることを確認してから実施する。

### 7.1 起動

端末 A で GSORB-SLAM を起動する。PLY を run 固有のフォルダに保存する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

mkdir -p "${RESULT_ROOT}/gsorb_ply"

ros2 launch gsorb_ros2 gsorb_rgbd_intball2.launch.py \
  use_sim_time:=true \
  start_stereo_depth:=true start_rgb_resize_relay:=true \
  sync_max_interval_s:=0.10 \
  iss_alignment:=true alignment_tf_cache_time:=<duration_s> \
  rviz:=false save_ply:=true \
  dataset_name:="${EXP_ID}_gsorb" \
  ply_output_directory:="${RESULT_ROOT}/gsorb_ply"
```

`sync_max_interval_s:=0.10` は ORB と同様、現 simulator bag に対する暫定条件である。正式条件へ移行するには、左右 stamp 差を 20 ms 以下に改善して `0.02` を使用する。

### 7.2 出力記録と再生

端末 B で出力を記録する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 bag record -o "${RESULT_ROOT}/gsorb_output_bag" \
  /gsorb_rgbd/path /gsorb_rgbd/odom /gsorb_rgbd/tracking_state \
  /gsorb_rgbd/aligned_body_path /gsorb_rgbd/ground_truth_path \
  /stereo/depth /stereo/left_rgb_200 /stereo/timing
```

端末 C で、ORB と**同じ**入力 bag・同じ `0.20` rate を再生する。

```bash
export ROS_DOMAIN_ID=45
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 bag play "${RESULT_ROOT}/input_bag" --rate 0.20 --disable-keyboard-controls
```

再生終了後、GSORB の初期化完了を待つ。`Init Gaussian Num: ...` を確認してから recorder を停止し、最後に launch を `Ctrl+C` で正常終了する。次が出れば PLY 保存成功である。

```text
Saved Gaussian PLY to .../GaussianModel.ply
Saved 3DGS-compatible Gaussian PLY to .../GaussianModel_3dgs.ply
```

```bash
ls -lh "${RESULT_ROOT}/gsorb_ply/GaussianModel"*.ply
```

## 8. 有効性判定

各出力 bag を評価する前に、次のすべてを満たすか確認する。満たさない run は削除せず `invalid` と記録し、再実験する。

|確認項目|有効条件|
|---|---|
|共通入力|両方式が同一の `${RESULT_ROOT}/input_bag` を使用|
|再生条件|両方式の rate と `ROS_DOMAIN_ID` が同じ|
|追跡|移動中に lost/reset がない。ORB は IMU 初期化後に map を作り直さない|
|時間カバー|対応済み pose の最初から最後が、移動区間の 90 % 以上を覆う|
|対応の連続性|対応 pose 間に 5 秒超の欠落がない|
|時刻対応|最大 estimate/truth 時刻差が 20 ms 以下|
|GSORB 入力|`/stereo/left_rgb_200` と `/stereo/depth` が継続して出力される|

前回のように ORB-SLAM3 が 5 点・0.3 秒、GSORB-SLAM が 8 点のみの場合は、軌跡図は作成できても精度結果を採用してはならない。

## 9. 真値評価と統一グラフの生成

評価器には必ず `--truth-bag` として共通入力 bag を渡す。これにより、ORB と GSORB の `trajectory_3d.png`、`trajectory_xy.png`、`relative_position_time.png` の真値線は同一になる。

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 run slam_iss_alignment plot_localization_bag.py \
  "${RESULT_ROOT}/orbslam3_output_bag" \
  --methods orbslam3 --max-time-diff 0.02 \
  --truth-bag "${RESULT_ROOT}/input_bag" \
  -o "${RESULT_ROOT}/orbslam3_results"

ros2 run slam_iss_alignment plot_localization_bag.py \
  "${RESULT_ROOT}/gsorb_output_bag" \
  --methods gsorb_rgbd --max-time-diff 0.02 \
  --truth-bag "${RESULT_ROOT}/input_bag" \
  -o "${RESULT_ROOT}/gsorb_results"
```

各結果フォルダには以下が出力される。

```text
<method>_results/
├── summary.json
├── <method>_matched_trajectory.csv
├── trajectory_3d.png                 # 赤: 共通真値、色線: 当該 SLAM
├── trajectory_xy.png                 # 赤: 共通真値、色線: 当該 SLAM
├── relative_position_time.png         # 実線: 真値、破線: SLAM の X/Y/Z 成分
├── <method>_position_error_time.png  # 赤: 誤差 0、色線: 位置誤差
└── <method>_rotation_error_time.png  # 赤: 誤差 0、色線: 姿勢誤差
```

`relative_position_time.png` は、横軸が共通真値の開始時刻からの経過時間、縦軸が開始位置からの X/Y/Z 変位である。実線が真値、同色の破線が当該 SLAM の推定値を表す。破線が大きく飛ぶ、または点が少ない場合は追跡が連続していないため、8節に従い無効と判定する。

## 10. 最終記録

次を `${RESULT_ROOT}` 内の実験ノートへ残す。

|項目|記録内容|
|---|---|
|実験ID|`${EXP_ID}`|
|飛行条件|地点列、GNC 4 パラメータ、各 goal の完了時刻|
|共通入力|bag path、Duration、画像・IMU・TF の message 数|
|ORB-SLAM3|launch 引数、再生 rate、初期化・lost/reset、採否理由|
|GSORB-SLAM|launch 引数、再生 rate、同期上限、PLY path、採否理由|
|真値照合|対応 pose 数、時間カバー、最大時刻差|
|評価値|位置・姿勢 RMSE / median / p95 / max / final（有効 run のみ）|

