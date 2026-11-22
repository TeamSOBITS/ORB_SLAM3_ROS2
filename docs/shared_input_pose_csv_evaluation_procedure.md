# 共有入力bag・pose-only CSVによる公平なSLAM比較手順

## 1. 目的

ORB-SLAM3 Stereo+IMU と GSORB-SLAM RGB-D に**同一の画像・IMU・Simulator truth・時刻列**を与え、
CPU/GPU競合を避けて別々に再生・評価する。

累積 `nav_msgs/Path`、PLY、PointCloud、SLAM map は保存しない。各SLAMの最新推定poseと
Simulator truth TFをCSVに保存するため、3D軌跡図、XYZ/RPY時系列図、MAE、RMSE、ATEを作成できる。

## 1.1 従来のORB-SLAM3再実験との関係

飛行条件とGNCの地点列は従来のORB-SLAM3再実験と同一であり、変更するのはSLAMの実行時刻だけである。

|項目|従来のORB-SLAM3再実験|本手順（完全一致比較）|
|---|---|---|
|シミュレータ・照明・GNC|起動し、固定条件を設定|同じ|
|開始地点への移動|計測外|同じ|
|飛行中のSLAM|ORB-SLAM3をライブ起動|起動しない|
|飛行中の保存|ORB pose・真値CSV|共通圧縮bag|
|飛行後|ORBを評価|同じbagをORB、GSORBへ別々に再生|
|比較する真値|方式ごとのライブ真値|同一bag内の完全に共通な真値|

これにより、入力・真値・時刻列を完全に同一にしつつ、同時実行によるCPU/GPU/メモリ競合を避ける。

## 1.2 固定する飛行条件と地点列

|項目|固定値|
|---|---|
|GNC motion profile|`fast`|
|姿勢参照|`face_travel`|
|pre-align / arrival align|`true` / `true`|
|照明|`ros2 run intball2_programs spawn_lights`の同一構成|
|真値|bag内`/tf`から復元する`iss_body <- body`|

```text
パターン1
計測外: 任意の初期地点 -> near_dock
計測内: near_dock -> nav_entry -> inspection_entry_3

パターン2
計測外: 任意の初期地点 -> jaxa_A
計測内: jaxa_A -> jaxa_B -> jaxa_A -> jaxa_C -> jaxa_A
                  -> jaxa_D -> jaxa_A -> jaxa_A_roll30 -> jaxa_A
                  -> jaxa_A_yaw30 -> jaxa_A -> jaxa_E_pitch30 -> jaxa_A
```

`jaxa_B`、`jaxa_C`、`jaxa_D`の前には必ず`jaxa_A`を経由する。各goalの成功後は5秒静止し、
開始・到着イベントを共有bagに記録する。

## 2. 保存するもの

### 2.1 共有入力bag（各パターン1本）

|保存するtopic|理由|
|---|---|
|左右の圧縮画像topic|両SLAMの共通視覚入力|
|左右 CameraInfo|復号・ステレオRGB-D生成|
|`/imu/imu`|ORB-SLAM3 Stereo+IMU入力|
|`/tf`, `/tf_static`|Simulator truthと座標変換|
|`/clock`|再生時刻の統一|
|`/slam_eval/waypoint_event`|同一地点区間の集計|

保存しない: raw画像、raw depth、PointCloud、SLAM Path、SLAM診断、RViz、PLY、Gaussian model。

### 2.2 各SLAM再生runのCSV

|ファイル|内容|
|---|---|
|`slam_poses_raw.csv`|最新poseのみ。累積Pathは保存しない|
|`truth_tf_raw.csv`|未加工TF。評価時に `iss_body <- body` を復元|
|`waypoint_events_raw.csv`|開始・到着イベント|
|`tracking_state_raw.csv`, `slam_diagnostics_raw.csv`|追跡異常・IMU状態|
|`raw_metadata.json`|件数・reset数・入力定義|

## 3. 実装

対象: `slam_iss_alignment/scripts/record_localization_raw_csv.py`

新しいROS parameter:

```text
save_path_messages := false
```

この値が `false` の場合、`slam_path_messages_raw.csv` を作らず、Path受信時の末尾poseだけを
`slam_poses_raw.csv` へ一度ずつ記録する。Pathメッセージは最新poseを取り出すためだけに購読し、
過去pose列やPath全体をファイルへ保存しない。

### ビルド

このスクリプト変更を反映するため、作業者が実行する。

```bash
cd ~/colcon_ws
colcon build --packages-select slam_iss_alignment
source install/setup.bash
```

## 4. 実験

### 4.1 共有入力のライブ取得

1. シミュレータ、照明、GNCを起動し、1.2節の固定条件を確認する。
2. `ros2 run intball2_programs spawn_lights`を実行し、照明を生成する。
3. SLAMは起動せず、開始地点へ計測外移動する。
3. MCAP + zstd圧縮で最小topicだけを記録する。圧縮画像topic名は環境で確認する。
4. パターン1または2を1.2節の地点列で一度だけ飛行し、各goalの直前・成功直後に
   `/slam_eval/waypoint_event` を送る。
5. 最終地点で10秒静止後、bagを停止する。ここで得たbagが両方式で唯一の共通入力となる。
6. パターン2を取得する前は、シミュレータ、照明、GNCを完全に再起動して固定条件を再設定する。

記録コマンドの雛形:

```bash
ros2 bag record --storage mcap --compression-mode file --compression-format zstd \
  /camera_left/image_raw/compressed /camera_right/image_raw/compressed \
  /camera_left/camera_info /camera_right/camera_info \
  /imu/imu /tf /tf_static /clock /slam_eval/waypoint_event \
  -o ~/slam_eval/shared_pattern1_input
```

実際に圧縮topicが無い場合は、ライブ取得前に圧縮relayを起動する。raw画像topicを記録対象へ
混在させない。10秒試験bagのサイズから本番容量を見積もる。

### 4.2 ORB-SLAM3単独再生

1. シミュレータ・GNC・GSORB-SLAMは停止する。
2. `ros2 bag play --clock` で共有bagを再生する。
3. 圧縮画像を復号してORB入力topicへrelayする。IMUはbagの`/imu/imu`を使用する。
4. ORB-SLAM3を `iss_alignment:=false` で起動する。
5. pose-only記録器を起動する。

```bash
ros2 run slam_iss_alignment record_localization_raw_csv.py --ros-args \
  -p use_sim_time:=true -p output_dir:=<ORB_RESULT_ROOT> \
  -p method:=orbslam3_stereo_imu -p scenario:=pattern1 \
  -p path_topic:=/orbslam3/path -p save_path_messages:=false \
  -p truth_parent_frame:=iss_body -p truth_child_frame:=body
```

bag再生完了後、記録器、ORB-SLAM3の順に停止する。

### 4.3 GSORB-SLAM単独再生

ORB runを完全に停止し、同じbagを先頭から再生する。GSORB-SLAMを単独起動し、同じ
pose-only記録器を次のように起動する。

```bash
ros2 run slam_iss_alignment record_localization_raw_csv.py --ros-args \
  -p use_sim_time:=true -p output_dir:=<GSORB_RESULT_ROOT> \
  -p method:=gsorb_rgbd -p scenario:=pattern1 \
  -p path_topic:=/gsorb_rgbd/path -p save_path_messages:=false \
  -p truth_parent_frame:=iss_body -p truth_child_frame:=body
```

GSORBは必ず `save_ply:=false` とする。

## 5. 評価と合格条件

1. 同じbag名・SHA256・開始/終了clock時刻をORB/GSORBのメタデータへ記録する。
2. 各runは最初の有効同期poseで一度だけSE(3)整列し、尺度補正は禁止する。
3. reset後に真値で再整列しない。
4. `slam_poses_raw.csv` と `truth_tf_raw.csv` の件数が0でないことを確認する。
5. 両方式のグラフでは同一bagのSimulator truthを紫、各SLAM推定を橙で重ねる。

この方式では同一入力・同一真値を保証でき、同時実行によるCPU/GPU/メモリ競合も発生しない。
