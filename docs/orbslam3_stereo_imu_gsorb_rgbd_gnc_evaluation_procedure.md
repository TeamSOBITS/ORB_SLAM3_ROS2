# ORB-SLAM3 Stereo+IMU と GSORB-SLAM Int-Ball2 RGB-D の真値誤差評価手順

## 1. 目的と比較の位置付け

GNC の名前付きTF地点への `move_to_client` 移動を用いて Int-Ball2 を動かし、以下の二つの自己位置推定**構成**それぞれについて、シミュレータ真値（`iss_body <- body` TF）に対する誤差を評価する。

|方式|入力|推定で使う情報|
|---|---|---|
|ORB-SLAM3|800×800 左右ステレオ画像、IMU|Stereo+IMU|
|GSORB-SLAM|800×800 左右画像から生成する200×200 RGB-D|RGB-D（IMUなし）|

本試験は **GSORB-SLAM VS ORB-SLAM3 の勝敗を決める試験ではない**。各方式が真値軌跡からどの程度ずれるかを、同一のGNCシナリオに対して個別に記録・確認する試験である。二方式の値を同じ表へ併記しても、優劣の断定や統計的な方式間比較は行わない。画像解像度、深度生成、IMU利用が異なるため、SLAMアルゴリズム単体の優劣は評価対象外とする。

真値との誤差を再現可能にするため、シミュレータを動かすのは共通入力bagの記録時だけとする。そのbagを、ORB-SLAM3とGSORB-SLAMでそれぞれ単独再生する。同時実行はRVizによる目視確認だけに用い、正式な誤差値には使わない。

```
GNC move_to_client（TF地点）
          │
          ▼
simulator: raw stereo / IMU / TF（真値）を一度だけ記録
          │
          ├── ORB-SLAM3 Stereo+IMU を単独再生 ──┐
          │                                      ├─ iss_body整列・真値照合・評価
          └── intball2_stereo → GSORB RGB-D を単独再生 ─┘
```

## 2. 評価指標と採否

定義は [slam_evaluation_metrics.md](../slam_evaluation_metrics.md) に従う。比較結果では単位を位置[m]、姿勢[deg]に統一する。

|分類|指標|主な用途|採否|
|---|---|---|---|
|絶対位置|時刻ごとの位置誤差、ATE RMSE / median / 95 percentile / max / final|各方式の軌跡全体と終端の真値からのずれ|必須|
|絶対姿勢|時刻ごとの姿勢誤差、姿勢RMSE / median / 95 percentile / max / final|GNCの方向転換を含む推定精度|必須|
|局所誤差|RPE並進・回転（1 s、可能なら0.5 m）|短区間のドリフト|必須。ただし後処理の追加が必要|
|頑健性|初期化成功、tracking lost / reset回数、推定有効率|追跡の安定性|必須|
|入力健全性|画像サイズ、encoding、左右stamp差、深度有効率|結果を採用できるか|必須|
|性能|入力fps、推定pose fps、CPU/GPU/メモリ|実時間性の参考|任意。精度表とは分ける|

既存の `plot_localization_bag.py` は、整列後Pathから位置・姿勢のATE系指標、対応CSV、軌跡・誤差グラフを出力する。RPE、tracking lost回数、リセット回数は現時点では自動集計しないため、評価を開始する前に同ツールの拡張を行うか、ログと対応済みCSVから別途計算する。RPE未算出の結果は「暫定結果」と明記する。

初期の有効poseを用いる6DoF剛体整列は許可する。Stereo/RGB-Dはいずれも実スケールを持つため、尺度を変えるSim(3)整列は行わない。

## 3. 実験条件

### 3.1 GNC条件

`move_to_client` の実行前に、次の順でパラメータを設定する。`motion_profile:=fast` は既定では姿勢固定・姿勢整列なしを指定するが、後から設定する三つのパラメータは次のgoalに対する明示的な上書きとして扱われる。

```bash
ros2 param set /guidance_node guidance.motion_profile fast
ros2 param set /guidance_node guidance.attitude_reference_mode face_travel
ros2 param set /guidance_node guidance.pre_align true
ros2 param set /guidance_node guidance.align_at_arrival true
```

各runで同じ出発地点、同じ名前付き地点列、同じ順番を使う。候補地点は `gnc_py/maps/iss_location.yaml` に定義されたTFである。最初は障害物のない短い往復を推奨する。

```text
開始地点 → nav_entry → inspection_entry_1 → nav_entry → capture_point_3 → jaxa_paper_goal
```

実際に使う地点列、各goalの開始・完了時刻、abort/cancelの有無を実験記録に残す。経路を変更した場合は別シナリオIDとし、同一の入力bagを共有しない。

### 3.2 入力と真値

|項目|ORB-SLAM3 Stereo+IMU|GSORB-SLAM RGB-D|
|---|---|---|
|左右画像|`/camera_right/image_raw`を左、`/camera_left/image_raw`を右|`intball2_stereo`へ左右rawを入力|
|IMU|`/imu/imu`（`ib2_msgs/IMU`をrelayで変換）|使用しない|
|RGB-D|使用しない|`/stereo/left_rgb_200`、`/stereo/depth`、200×200|
|真値|`/tf`、`/tf_static`の`iss_body <- body`|同左|

GSORBのStereo深度の左右stamp許容値は、正式評価では20 ms以下とする。現在のシミュレータで0.10 sを使う場合、その結果は**暫定比較**である。bagごとに `/stereo/timing` の `sync_interval_dropped_messages`、`sync_matched_bundles`、深度fps、左右時刻差を保存する。深度が出ないからといってheader stampを変更してはならない。

## 4. 事前準備

### 4.1 ビルドと起動確認

必要な変更を反映した後、使用者が次を実行する。

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  orbslam3 gsorb_ros2 intball2_stereo slam_iss_alignment sobits_intball2_gnc \
  --symlink-install --parallel-workers 1
source install/setup.bash
```

シミュレータ起動後、GNCが未起動の場合だけ、別々の端末でGNCを起動する。すでに`gnc_bringup.launch.py`と`guidance.launch.py`が起動中なら、再起動せず次節へ進む。

```bash
ros2 launch sobits_intball2_gnc gnc_bringup.launch.py
ros2 launch sobits_intball2_gnc guidance.launch.py
```

多重起動を避け、`/guidance_node`と`/gnc/move_to`が存在することを確認する。

```bash
ros2 node list | rg guidance_node
ros2 action list | rg /gnc/move_to
```

### 4.2 記録対象と実験ID

実験IDを `gnc_<scenario>_<YYYYMMDD_HHMM>` とする。例では `gnc_nav_inspection_YYYYMMDD_HHMM` を用いる。入力bagには、SLAMの出力やPLYを入れない。rawセンサ・真値・GNC指令だけを一度記録する。

必須トピック:

```text
/clock
/tf
/tf_static
/camera_left/image_raw
/camera_right/image_raw
/camera_left/camera_info
/camera_right/camera_info
/imu/imu
/gnc/trajectory_setpoint
/gnc/checkpoints
/ctl/status
```

`/tf`には真値の`iss_body <- body`が含まれることを、記録前に確認する。

```bash
ros2 run tf2_ros tf2_echo iss_body body
```

## 5. 共通入力bagの記録（シミュレータ上で一度だけ）

1. シミュレータ、`gnc_bringup.launch.py`、`guidance.launch.py`を起動する。SLAM、`intball2_stereo`、GSORBは起動しない。
2. 3.1節の4パラメータを順に設定し、`ros2 param get`で値を記録する。
3. bag記録を開始する。

```bash
mkdir -p ~/slam_eval/bags
ros2 bag record -o ~/slam_eval/bags/gnc_nav_inspection_YYYYMMDD_HHMM \
  /clock /tf /tf_static \
  /camera_left/image_raw /camera_right/image_raw \
  /camera_left/camera_info /camera_right/camera_info /imu/imu \
  /gnc/trajectory_setpoint /gnc/checkpoints /ctl/status
```

4. 初期化のため10秒間静止する。
5. 別端末で地点を一つずつ送る。`move_to_cliant`ではなく、正しい実行名は `move_to_client` である。

```bash
ros2 run sobits_intball2_gnc move_to_client nav_entry
ros2 run sobits_intball2_gnc move_to_client inspection_entry_1
ros2 run sobits_intball2_gnc move_to_client nav_entry
ros2 run sobits_intball2_gnc move_to_client capture_point_3
ros2 run sobits_intball2_gnc move_to_client jaxa_paper_goal
```

6. 各goalが完了した後、5秒間静止して次のgoalを送る。最後のgoal完了後も10秒間静止する。
7. `Ctrl+C`でbag記録を停止する。bag名、地点列、各goalの結果、GNCパラメータ、git revision、PC/GPU状態を実験ノートに記録する。

bagの再利用前に、画像・IMU・TFが記録されていることを確認する。

```bash
ros2 bag info ~/slam_eval/bags/gnc_nav_inspection_YYYYMMDD_HHMM
```

## 6. ORB-SLAM3 Stereo+IMU の単独再生

シミュレータおよびGNCを停止し、live topicが混入しない状態にする。各端末でROS環境をsourceする。

1. ORB-SLAM3を起動する。IMU初期化の余裕とbag全体のTFを扱うため、TF cacheを十分大きくする。`<bag_duration_s>`は `ros2 bag info`のDuration以上とする。

```bash
ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo-inertial \
  use_sim_time:=true \
  rectify:=false equalize:=false \
  left_topic:=/camera_right/image_raw \
  right_topic:=/camera_left/image_raw \
  imu_topic:=/imu/imu imu_msg_type:=ib2 \
  map_frame_id:=orbslam3_map \
  max_stereo_time_diff:=0.10 \
  max_image_pair_buffer:=5000 \
  iss_alignment:=true alignment_tf_cache_time:=<bag_duration_s> \
  rviz:=false map_gui:=false
```

`max_stereo_time_diff` は、事前にbagの左右stamp差を確認して決める。本bagでは20 msを超える差が継続的にあるため、暫定条件として `0.10` s を用いる。`max_image_pair_buffer` の既定値はライブ運用向けの `5` である。bag再生では処理遅れで古いステレオ対を破棄すると、ORB-SLAM3が時刻飛びとしてリセットするため、入力bagの画像数以上（本実験では `5000`）を指定する。

2. 出力bagを記録する。

```bash
ros2 bag record -o ~/slam_eval/bags/orbslam3_stereo_imu_run01_YYYYMMDD_HHMM \
  /orbslam3/path /orbslam3/odom \
  /orbslam3/aligned_body_path /orbslam3/ground_truth_path \
  /orbslam3/current_frame /orbslam3/imu
```

3. 共通入力bagを再生する。入力bagにはすでに `/clock` を記録しているため、`--clock` は付けない（二重発行すると時刻が巻き戻る）。再生処理が追いつかずステレオ対が破棄されることを防ぐため、まず `0.20` で実施する。GSORBよりも先にORBを実施し、少なくとも3回繰り返す。

```bash
ros2 bag play ~/slam_eval/bags/gnc_nav_inspection_YYYYMMDD_HHMM --rate 0.20
```

4. 再生終了後5秒待って出力bagを停止し、ORB-SLAM3 launchを停止する。`New Map created`、IMU初期化、tracking lost/resetをログに記録する。

## 7. GSORB-SLAM Int-Ball2 RGB-D の単独再生

シミュレータ、GNC、ORB-SLAM3が停止していることを確認する。GSORBの統合launchはraw stereoから深度と200×200 RGBを作るため、共通入力bagだけを再生する。

1. GSORBを起動する。正式条件では`sync_max_interval_s:=0.02`、現シミュレータの暫定確認では`0.10`を明記して使う。**各GSORB runで`save_ply:=true`とし、PLYと3DGS互換PLYを保存する。** runごとに固有の`dataset_name`・`ply_output_directory`を指定して、既存結果を上書きしない。

```bash
ros2 launch gsorb_ros2 gsorb_rgbd_intball2.launch.py \
  use_sim_time:=true \
  start_stereo_depth:=true start_rgb_resize_relay:=true \
  sync_max_interval_s:=0.10 \
  iss_alignment:=true alignment_tf_cache_time:=<bag_duration_s> \
  rviz:=false save_ply:=true \
  dataset_name:=gnc_nav_inspection_gsorb_run01 \
  ply_output_directory:=~/colcon_ws/src/gsorb_ros2/config/gnc_nav_inspection_gsorb_run01
```

2. 出力bagを記録する。

```bash
ros2 bag record -o ~/slam_eval/bags/gsorb_rgbd_run01_YYYYMMDD_HHMM \
  /gsorb_rgbd/path /gsorb_rgbd/odom /gsorb_rgbd/tracking_state \
  /gsorb_rgbd/aligned_body_path /gsorb_rgbd/ground_truth_path \
  /stereo/depth /stereo/left_rgb_200 /stereo/timing
```

3. 入力bagをGSORBの処理能力以下の速度で再生する。まず`0.20`で行い、全入力を処理できることを確認してから必要に応じて上げる。

```bash
ros2 bag play ~/slam_eval/bags/gnc_nav_inspection_YYYYMMDD_HHMM --clock --rate 0.20
```

4. 再生終了後、GSORBの初期化と処理が完了するまで待つ。出力bagを停止してからGSORB launchを正常終了する。`Saved Gaussian PLY to ...`および`Saved 3DGS-compatible Gaussian PLY to ...`が出るまで待ち、次の2ファイルを確認する。`Ctrl+C`を初期化前に押すと空Gaussianで保存に失敗するため、`Init Gaussian Num`を確認してから終了する。

```bash
ls -lh ~/colcon_ws/src/gsorb_ros2/config/gnc_nav_inspection_gsorb_run01/GaussianModel*.ply
```

5. `run02`、`run03`も同じ入力bag・同じ再生速度・同じlaunch引数で繰り返す。ただし`dataset_name`と`ply_output_directory`の末尾を各run名へ変更する。

## 8. 事後評価とグラフ

各方式の出力bagを個別に評価する。現在の評価器は1 bagに必要な方法のPathが入っていればよいため、`--methods`を一方式だけ指定する。

```bash
ros2 run slam_iss_alignment plot_localization_bag.py \
  ~/slam_eval/bags/orbslam3_stereo_imu_run01_YYYYMMDD_HHMM \
  --methods orbslam3 --max-time-diff 0.02 \
  -o ~/slam_eval/results/orbslam3_stereo_imu_run01_YYYYMMDD_HHMM

ros2 run slam_iss_alignment plot_localization_bag.py \
  ~/slam_eval/bags/gsorb_rgbd_run01_YYYYMMDD_HHMM \
  --methods gsorb_rgbd --max-time-diff 0.02 \
  -o ~/slam_eval/results/gsorb_rgbd_run01_YYYYMMDD_HHMM
```

各 `summary.json` から位置・姿勢のRMSE、median、95 percentile、max、final、対応pose数、最大時刻差を**方式ごとの真値誤差表**へ転記する。二方式を横に並べる場合も、差分・順位・勝敗は算出しない。対応pose数、開始・終了真値時刻、真値の開始終端距離が各方式で共通入力bagと整合することを確認する。異なる場合は再生・初期化・追跡失敗の影響を確認し、同じ区間に切り出すかrunを無効にする。

出力する成果物は次とする。

```text
results/<method>_runNN/
├── summary.json
├── <method>_matched_trajectory.csv
├── trajectory_3d.png
├── trajectory_xy.png
├── relative_position_time.png
├── position_error_time.png
└── rotation_error_time.png
```

3回以上のrunについて、各指標の中央値、最小、最大を最終表に示す。RPEとtracking統計を実装後は、同じ表に1 s RPEの中央値/95 percentileとtracking有効率も追記する。

## 9. RViz2での確認

ライブ記録中または単独再生中に確認する場合、Fixed Frameを`iss_body`とし、当該方式の以下を表示する。

* ORB-SLAM3: `/orbslam3/aligned_body_path`、`/orbslam3/ground_truth_path`、`/orbslam3/current_frame`
* GSORB-SLAM: `/gsorb_rgbd/aligned_body_path`、`/gsorb_rgbd/ground_truth_path`、`/stereo/left_rgb_200`、`/stereo/depth`、`/gsorb_rgbd/tracking_state`

二方式の同時表示には `rgbd_comparison.rviz` を使用できるが、GPU/CPU競合を防ぐため正式な数値測定中のRVizは無効にする。

## 10. 無効・再試験条件

以下のいずれかに該当するrunは真値誤差表から除外し、理由を記録する。

* 共通入力bagにTF真値、左右画像、CameraInfo、IMUのいずれかがない。
* GNCの地点列、プロファイル、姿勢パラメータが基準runと異なる。
* ORB-SLAM3とGSORB-SLAMで異なる共通入力bagを使った。
* GSORBのRGB/depthが200×200でない、深度が`32FC1`・mでない、または深度が継続的に出ていない。
* GSORBの左右stamp差が20 ms超であるのに、正式結果として扱った。
* 時刻対応が20 msを超える、真値の比較区間が一致しない、または初期化前のposeを評価に含めた。
* tracking lost/reset後の別マップを、初期化済みの同一軌跡として連結した。

## 11. 実験記録テンプレート

|項目|記録値|
|---|---|
|実験ID / シナリオ|`gnc_<scenario>_<timestamp>`、地点列|
|GNC設定|4パラメータ、goalの開始/完了、abort/cancel|
|入力bag|パス、duration、メッセージ数、git revision|
|入力健全性|左右stamp差、深度fps、有効率、画像サイズ・encoding|
|ORB run|bag、再生rate、初期化、lost/reset、ATE/RPE|
|GSORB run|bag、再生rate、同期上限、初期化、lost、ATE/RPE|
|真値照合|対応pose数、平均/最大時刻差、比較区間|
|結論|各方式の真値誤差の範囲、暫定条件・除外run（方式間の優劣は記載しない）|

