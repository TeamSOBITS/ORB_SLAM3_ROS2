# ORB-SLAM3 / GSORB-SLAM 共通 `intball2_stereo` 深度による RGB-D 自己位置推定比較手順

## 1. 目的と比較範囲

Int-Ball2 シミュレータのステレオ画像から `intball2_stereo` が生成した深度を、**同一の RGB-D 入力**として ORB-SLAM3 RGB-D と GSORB-SLAM RGB-D に与え、`iss_body` 基準のシミュレータ真値と比較する。

この試験で比較するのは RGB-D フロントエンド／追跡・地図最適化を含む自己位置推定の結果である。ORB-SLAM3 の直接ステレオ方式、IMU 融合、あるいは 800×800 深度と 200×200 深度の優劣を直接比較する試験ではない。

```
camera_left/right (800 x 800, 同時刻)
             │
             ├─ intball2_stereo ──> /stereo/depth (200 x 200, 32FC1 [m])
             │                         /stereo/camera_info
             └─ RGB 縮小・時刻整合リレー ─> /stereo/left_rgb_200 (200 x 200, rgb8)
                                              │
                         ┌────────────────────┴────────────────────┐
                         │                                         │
              ORB-SLAM3 RGB-D                           GSORB-SLAM RGB-D
                         │                                         │
               iss_body 整列・真値生成                 iss_body 整列・真値生成
                         └────────────────────┬────────────────────┘
                                              │
                           ATE / RPE / 軌跡 / tracking 状態を比較
```

`/stereo/left_rgb_200` は本手順で定める新規の共通 RGB トピック名である。実装時に別名を採用した場合は、以降の全 launch 引数・記録トピックを同じ名前に一括して置き換える。

## 2. 公平な入力条件（固定する条件）

|項目|固定値・条件|確認方法|
|---|---|---|
|RGB|`/stereo/left_rgb_200`、200×200、`rgb8`|`ros2 topic echo --once /stereo/left_rgb_200`|
|深度|`/stereo/depth`、200×200、`32FC1`、単位 m、無効値は NaN|`ros2 topic echo --once /stereo/depth`|
|内部パラメータ|`fx=fy=119.17577090035485`、`cx=cy=99.75`|`/stereo/camera_info` と両設定 YAML|
|RGB と深度の時刻|同一 `header.stamp`（許容差 0 ms）|記録 bag から検査|
|深度生成|同一の `intball2_stereo` パラメータ（現設定は downsample=4）|`stereo_params.yaml` を保存|
|運動|同一の入力 bag を再生する。live 運動は一度だけ記録する|第 5 節|
|真値|`iss_body <- body` TF から取得|整列ノードの `ground_truth_path`|
|実行モード|ORB-SLAM3 は `mode:=rgbd`。IMU は入力しない|launch コマンド|

RGB を GSORB-SLAM 側だけで縮小することは、この試験では使用しない。両方式に完全に同じ画像メッセージを渡すため、事前縮小済み RGB を両方に渡し、GSORB-SLAM の `resize_rgb_to_depth:=false` を使用する。

## 3. 実験開始前の必須実装・確認

以下が完了していない場合、この試験は開始しない。特に、以前の測定で左右画像のタイムスタンプ差が 66--100 ms だった。`intball2_stereo` の既定同期上限は 20 ms のため、この状態で同期幅だけを拡大すると、対応しない画像から作った深度を評価してしまう。

|ID|必須項目|現状|完了条件|
|---|---|---|---|
|P1|左右カメラの同期|要修正|`/camera_left/image_raw` と `/camera_right/image_raw` の差が 20 ms 以下（推奨 0 ms）|
|P2|共通 RGB 縮小・時刻整合リレー|未実装|RGB を 200×200 に縮小し、対応する深度と同じ stamp を持つ `/stereo/left_rgb_200` を publish|
|P3|ORB 用 Int-Ball2 RGB-D YAML|未作成|200×200、上表 K、`Camera.RGB: 1`、`DepthMapFactor: 1.0` の専用 YAML を作成|
|P4|ORB RGB-D の `iss_body` 整列|未接続|`orbslam3.launch.py` が `mode=rgbd` でも整列ノードを起動し、`/orbslam3/*_path` を publish|
|P5|GSORB RGB-D の `iss_body` 整列|未接続|`gsorb_rgbd_intball2.launch.py` が整列ノードを起動し、専用 prefix の path を publish|
|P6|評価器・比較 RViz|RGB-D 未定義|RGB-D の 2 系統の path を扱えるよう `plot_localization_bag.py` と RViz 設定を拡張|

P1 はカメラ／シミュレータ側で解決する。`stereo_params.yaml` の `sync.max_interval_sec` を 0.08--0.10 秒へ増やすことは、正式評価の対策にはしない。

### 暫定比較（シミュレータを変更できない場合）

左右画像を同時刻化できない場合に限り、`sync_max_interval_s:=0.10`を用いた**暫定比較**を行ってよい。この結果は「最大100 msの左右時刻差を許容した`intball2_stereo`深度に対する相対比較」であり、正式な自己位置推定精度の結論には使用しない。

```bash
ros2 launch intball2_stereo stereo.launch.py \
  backend:=cpp use_sim_time:=true sync_max_interval_s:=0.10
```

暫定比較では、各runについて`/stereo/timing`から`four_stream_source_stamp_span_sim_s`の最大値、深度の有効FPS、移動速度を必ず保存する。移動は低速にし、左右画像の取得時刻差を後から隠すためのheader書換えは行わない。

P3 の設定ファイル例の配置先は次とする。

```
ORB_SLAM3_ROS2/config/rgb-d/IntBall2_stereo_depth_200.yaml
```

この YAML の `Camera.width`、`Camera.height`、`Camera.fx`、`Camera.fy`、`Camera.cx`、`Camera.cy`、`Camera.RGB`、`DepthMapFactor` は上表と一致させる。`Camera.bf` は RGB-D の深度値を再計算する値ではないが、既存の ORB-SLAM3 RGB-D 設定との整合を確認して記録する。

P4/P5 では、各 SLAM の生のカメラ軌跡を `slam_iss_alignment` に渡す。整列後の pose は `iss_body` 座標系、真値は同じ姿勢・同じタイムスタンプで得る。RGB-D 用の推奨出力 prefix は、既存ステレオ結果と混同しないよう次とする。

|方式|生 path（実装後に確認）|整列後 path|真値 path|
|---|---|---|---|
|ORB-SLAM3 RGB-D|`/orbslam3/path`|`/orbslam3_rgbd/aligned_body_path`|`/orbslam3_rgbd/ground_truth_path`|
|GSORB-SLAM RGB-D|`/gsorb_rgbd/path`|`/gsorb_rgbd/aligned_body_path`|`/gsorb_rgbd/ground_truth_path`|

ORB-SLAM3 の可視化実装は現在 `/orbslam3/path` を publish するが、RGB-D launch はまだ整列を起動しない。実装後、上表の生 path が実際に存在することを `ros2 topic list` で確認してから整列の `path_topic` を確定する。

## 4. 評価項目と判定

|分類|評価項目|算出・記録|
|---|---|---|
|位置精度|ATE RMSE / mean / median / max [m]|同時刻に対応付けた `iss_body` 軌跡との差|
|姿勢精度|姿勢 RMSE / mean / median / max [deg]|同じ対応点のクォータニオン角度差|
|相対精度|RPE（1 秒および一定距離間隔）|並進 [m]・回転 [deg]|
|終端誤差|最終位置・姿勢誤差|移動完了時点の真値との差|
|頑健性|tracking lost 回数、再局在化回数、軌跡有効率|状態 topic・ログ・入力フレーム数から集計|
|性能|実効処理 FPS、CPU/GPU、メモリ|同一 PC・同一再生速度で記録。精度と別表にする|
|入力健全性|RGB/depth サイズ、K、エンコーディング、stamp 差、NaN 比率|各 bag について表に残す|

一次判定は位置 ATE RMSE、姿勢 RMSE、tracking lost 回数とする。片方が低い ATE でも、対応点数・時刻差・入力同期条件が異なる結果は比較対象にしない。各方式を最低 3 回再生し、中央値とばらつきを報告する。

## 5. 共通入力 bag の作成（live は一度だけ）

### 5.1 起動と入力健全性確認

ターミナルごとに ROS 環境を source する。

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash
ros2 launch intball2_stereo stereo.launch.py backend:=cpp use_sim_time:=true
```

RGB 縮小リレーを起動する。このノードは左 RGB の header stamp を保存して
`/stereo/left_rgb_200`を publish する。`intball2_stereo`の深度出力も同じ左画像の
stamp を継承するため、第 2 節の stamp 一致を必ず実測確認する。

```bash
ros2 run intball2_stereo rgb_resize_relay --ros-args \
  -p input_topic:=/camera_left/image_raw \
  -p output_topic:=/stereo/left_rgb_200 \
  -p output_width:=200 -p output_height:=200
```

以下を満たすことを確認する。

```bash
ros2 topic echo --once /stereo/camera_info
ros2 topic echo --once /stereo/depth
ros2 topic echo --once /stereo/left_rgb_200
ros2 topic hz /stereo/depth
```

`/stereo/camera_info` の幅・高さが 200、K が第 2 節の値であり、深度が `32FC1` [m] であることを記録する。左右 raw 画像と RGB/depth の stamp 差を記録 bag から数値検査し、P1 と第 2 節を満たさなければ中止する。

### 5.2 共通入力を記録する

SLAM はこの段階では起動しない。真値、共通 RGB-D、時刻を一つの bag に保存する。

```bash
mkdir -p ~/slam_eval/bags
ros2 bag record -o ~/slam_eval/bags/rgbd_common_YYYYMMDD_HHMM \
  /clock /tf /tf_static \
  /stereo/left_rgb_200 /stereo/depth /stereo/camera_info
```

計測を開始して初期化が安定するまで静止し、その後、既存の実験と同じ移動量・速度で往路、停止、復路を行う。

```bash
ros2 run intball2_programs move_relative --ros-args \
  -p x:=<x_m> -p y:=<y_m> -p z:=<z_m> -p yaw:=<yaw_rad>
```

`move_relative` のパラメータ名・移動コマンドは使用中の版で `--help` を確認し、実験記録へ実値を貼り付ける。完了後 5 秒静止して bag を停止する。bag 名、git revision、`stereo_params.yaml`、RGB 縮小リレー設定、カメラ stamp 差を実験ログへ保存する。

## 6. 同一 bag による各方式の再生

再生試験は方式ごとに別の ROS domain または完全に停止した ROS グラフで行う。これにより live シミュレータからの追加メッセージを混入させない。比較対象となる 2 方式は、同じ `rgbd_common_*` bag を同じ再生レートで使用する。

### 6.1 ORB-SLAM3 RGB-D

P3/P4 完了後の起動例である。

```bash
ros2 launch orbslam3 orbslam3.launch.py \
  mode:=rgbd \
  config_file:=rgb-d/IntBall2_stereo_depth_200.yaml \
  rgb_topic:=/stereo/left_rgb_200 \
  depth_topic:=/stereo/depth \
  use_sim_time:=true rviz:=false map_gui:=false \
  map_frame_id:=orbslam3_rgbd_map iss_alignment:=true
```

別ターミナルで出力を記録してから再生する。

```bash
ros2 bag record -o ~/slam_eval/bags/orbslam3_rgbd_runNN_YYYYMMDD_HHMM \
  /orbslam3/path /orbslam3/odom \
  /orbslam3_rgbd/aligned_body_path /orbslam3_rgbd/ground_truth_path

ros2 bag play ~/slam_eval/bags/rgbd_common_YYYYMMDD_HHMM --clock
```

### 6.2 GSORB-SLAM RGB-D

P5 完了後の起動例である。現在の `gsorb_rgbd_intball2.launch.py` には `use_sim_time` と `iss_alignment` 引数がないため、P5 で追加した後に使用する。

```bash
ros2 launch gsorb_ros2 gsorb_rgbd_intball2.launch.py \
  rgb_topic:=/stereo/left_rgb_200 depth_topic:=/stereo/depth \
  resize_rgb_to_depth:=false \
  use_sim_time:=true rviz:=false save_ply:=false \
  map_frame_id:=gsorb_rgbd_map iss_alignment:=true
```

```bash
ros2 bag record -o ~/slam_eval/bags/gsorb_rgbd_runNN_YYYYMMDD_HHMM \
  /gsorb_rgbd/path /gsorb_rgbd/odom /gsorb_rgbd/tracking_state \
  /gsorb_rgbd/aligned_body_path /gsorb_rgbd/ground_truth_path

ros2 bag play ~/slam_eval/bags/rgbd_common_YYYYMMDD_HHMM --clock
```

各 run で入力メッセージ数、SLAM が受信したフレーム数、初期化時刻、追跡終了時刻をログに残す。TF を含む bag の再生が速すぎて整列ノードが真値を検索できない場合は、整列ノードの TF キャッシュを bag 時間以上に設定するか、再生レートを下げる。補間・外挿による真値の捏造はしない。

## 7. RViz2 による計測中の確認

P6 で更新した比較 RViz 設定を使う。Fixed Frame は `iss_body` とし、少なくとも次を表示する。

* `/orbslam3_rgbd/aligned_body_path`（青）と `/orbslam3_rgbd/ground_truth_path`（淡青）
* `/gsorb_rgbd/aligned_body_path`（橙）と `/gsorb_rgbd/ground_truth_path`（淡橙）
* `TF`、`/stereo/left_rgb_200`、`/stereo/depth`、各方式の tracking state

単独再生時は当該方式と真値だけを表示する。二方式を同時に表示する場合でも、正式な精度値は第 6 節の独立再生 bag から算出する。

```bash
ros2 launch slam_iss_alignment rgbd_comparison_rviz.launch.py use_sim_time:=true
```

`rgbd_comparison.rviz`は RGB-D 用に追加した設定であり、`iss_body`を Fixed Frame として
両推定・両真値・共通 RGB・共通深度を表示する。

## 8. 集計・グラフ出力

`slam_iss_alignment/scripts/plot_localization_bag.py`に`orbslam3_rgbd`と`gsorb_rgbd`の
topic mappingを追加した。2方式の整列結果を同じ出力 bag に記録した場合は次で集計できる。

```bash
ros2 run slam_iss_alignment plot_localization_bag.py \
  ~/slam_eval/bags/rgbd_comparison_output_YYYYMMDD_HHMM \
  --methods orbslam3_rgbd gsorb_rgbd \
  --max-time-diff 0.02 \
  -o ~/slam_eval/results/rgbd_comparison_YYYYMMDD_HHMM
```

独立再生を採用する場合は、まず方式別結果を個別に集計し、真値 path の開始・終了 stamp と pose 数が一致することを確認して比較表に転記する。

集計では、各 run から以下を出力する。

* XY / XZ / YZ 軌跡（推定と真値）
* 時間に対する位置誤差・姿勢誤差
* 対応済み軌跡 CSV（stamp、位置、姿勢、誤差、時刻差）
* run ごとの `summary.json` と、3 回以上の中央値・最小・最大の比較表

評価で採用する対応点の最大時刻差は 20 ms 以下とし、実際の mean/max 時刻差と対応点数を `summary.json` に併記する。個別 bag の結果を比較するため、真値 path の一致（pose 数、開始・終了 stamp、ハッシュまたは差分）が確認できた run だけを並べる。

## 9. 実験報告テンプレート

|項目|記録内容|
|---|---|
|実験 ID / 日時|`rgbd_common_*` と各 run bag 名|
|入力の検証|左右 stamp 差、RGB-depth stamp 差、サイズ、K、深度単位、NaN 比率|
|設定|各 YAML、launch 引数、git revision、CPU/GPU、再生レート|
|運動|`move_relative` の全パラメータ、停止時間|
|ORB-SLAM3|ATE/RPE/終端誤差、tracking、処理性能|
|GSORB-SLAM|ATE/RPE/終端誤差、tracking、処理性能|
|妥当性|真値一致、対応点数、時刻差、除外 run と理由|
|結論|精度差、再現性、次に変える条件を一項目だけ記載|

## 10. 中止・再試験条件

次のいずれかがあれば結果を無効とし、原因を修正して共通入力 bag の作成からやり直す。

* 左右 raw 画像の stamp 差が 20 ms を超える、または RGB/depth stamp が一致しない。
* RGB と深度の幅・高さ・内部パラメータ・単位が一致しない。
* 片方だけが縮小・補間・深度穴埋めなど、相手にない前処理を行う。
* `iss_body` 固定フレームで真値と整列軌跡を同時に表示できない。
* 対応点の最大時刻差が 20 ms を超える、または真値 path が各方式で異なる。

