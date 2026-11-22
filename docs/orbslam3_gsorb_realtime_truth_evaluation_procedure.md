# ORB-SLAM3 / GSORB-SLAM リアルタイム自己位置推定精度評価手順

> 2026-11-18に実施したORB-SLAM3 Stereo+IMU実験の失敗原因、口頭説明用要約、再実験方針は
> [ORB-SLAM3 Stereo+IMU 実験の失敗原因と今後の方針](orbslam3_stereo_imu_experiment_failure_analysis_20261118.md)を参照する。
> 微小重力対応を実装する場合は、
> [ORB-SLAM3 Stereo+IMU 微小重力対応 実装・検証手順書](orbslam3_microgravity_imu_implementation_procedure.md)に従う。

## 1. 目的

Int-Ball2 シミュレータをリアルタイムで飛行させながら、次の二構成の自己位置推定を
シミュレータ真値と比較する。

|比較対象|入力・構成|
|---|---|
|ORB-SLAM3 Stereo+IMU|800×800 左右ステレオ画像 + IMU|
|GSORB-SLAM RGB-D|左右画像から生成する 200×200 RGB-D、IMU なし|

この試験では、事前に記録した入力 bag を SLAM へ再生せず、計測時にも rosbag を作成しない。
各 run で SLAM と共通ライブ評価器を同時実行し、推定 pose、同時刻の真値、誤差、地点イベントを
CSVへ逐次保存する。raw画像、深度、IMU、累積Pathは保存しない。

```text
live simulator / GNC
  ├─ live camera・IMU ──> 試験対象 SLAM ──> 推定軌跡
  ├─ /tf: iss_body <- body ───────────────> 共通真値
  └─ GNC 状態・地点到着情報
                 └──────── live CSV evaluator ──> CSV・summary・グラフ
```

ORB-SLAM3 と GSORB-SLAM は同時に起動しない。同時起動による CPU/GPU/メモリ競合を
避け、`方式 × シナリオ × 反復番号` ごとにシミュレータを初期化して単独実行する。

## 2. 固定する実験条件

今回は**簡易計画**を採用し、各`方式 × パターン`を1回ずつ、合計4 run実施する。

|項目|固定値|
|---|---|
|GNC motion profile|`fast`|
|姿勢参照|`face_travel`|
|pre-align / arrival align|`true` / `true`|
|SLAM 実行|live、各方式を単独実行|
|計測開始|計測開始地点への到着・静定後|
|真値の定義|ライブ `/tf` の `iss_body <- body`|
|座標系|位置・軌跡は `iss_body` 座標系|
|整列|最初の有効 SLAM pose による SE(3) 整列。尺度補正は禁止|
|位置・ATE の報告単位|mm|
|姿勢の報告単位|deg|
|反復回数|今回は各条件1 run（合計4 run）|
|照明|`spawn_lights` の同一ライト構成を全 run で維持|
|PLY|生成・保存しない（`save_ply:=false`）|

方式間で異なる run の真値軌跡を一つの「共通軌跡」とみなして流用してはならない。
ライブ飛行では制御誤差により実軌跡が run ごとに異なるため、各推定値は必ず同じ
run で記録した `/tf` と照合する。「真値を統一する」とは、全方式、全表、全グラフで
真値の取得元、フレーム、補間、時刻対応規約を統一することを意味する。

### 2.1 run 数

ライブ試験では、同じ条件でも制御誤差、SLAM 初期化、処理タイミングにより結果が変動する。
本手順では時間を抑えるため、標準計画を各条件2回、動作確認を主目的とする簡易計画を各条件
1回とする。

|計画|ORB パターン1/2|GSORB パターン1/2|合計|
|---|---:|---:|---:|
|標準（各条件2回）|2 + 2 run|2 + 2 run|8 run|
|簡易（各条件1回）|1 + 1 run|1 + 1 run|4 run|

標準計画は `2方式 × 2パターン × 2反復 = 8 run`、簡易計画は
`2方式 × 2パターン × 1反復 = 4 run` である。1回では再現性を評価できず、2回でも
平均とrun間差は示せるが、信頼できる標準偏差や失敗率の推定には不足する。この制約を
最終報告へ明記する。すべて独立したライブ飛行とし、可能なら方式の実行順を交互にする。

今回実行する4 runは次のとおりである。

|順序|方式|パターン|run|
|---:|---|---|---|
|1|ORB-SLAM3 Stereo+IMU|パターン1|run01|
|2|GSORB-SLAM RGB-D|パターン1|run01|
|―|パターン間の完全再起動と「準備完了」再確認|―|―|
|3|ORB-SLAM3 Stereo+IMU|パターン2|run01|
|4|GSORB-SLAM RGB-D|パターン2|run01|

方式の実行順を変更する場合も、両パターンで同じ順序を使う。今回の結果から平均、標準偏差、
失敗率を推定せず、各方式・各パターンの1回の観測結果として報告する。

## 3. シナリオ

### 3.1 パターン 1: Dock から Inspection への経路

計測前移動と評価区間を分離する。

```text
計測外: 任意の初期地点 -> near_dock
計測内: near_dock -> nav_entry -> inspection_entry_3
```

`near_dock` 到着後、並進速度・角速度が静定したことを確認してから SLAM とライブCSV計測を
開始する。`near_dock` までの移動を評価軌跡へ含めない。

### 3.2 パターン 2: JAXA 並進・回転地点

要求する論理的な地点列は次とする。

```text
計測外: 任意の初期地点 -> jaxa_A
計測内: jaxa_A -> jaxa_B -> jaxa_A
                  -> jaxa_C -> jaxa_A
                  -> jaxa_D -> jaxa_A
                  -> jaxa_A_roll30 -> jaxa_A jaxa_A_yaw30 -> jaxa_A jaxa_E_pitch30 -> jaxa_A
```

すべて現行の `sobits_intball2_gnc/gnc_py/maps/iss_location.yaml` に存在する名称をそのまま
使用する。`jaxa_B`、`jaxa_C`、`jaxa_D`、`jaxa_A_roll30`、`jaxa_A_yaw30`、`jaxa_E_pitch30` 
の各地点からは、次の地点へ直接移動せず、必ず
一度 `jaxa_A` へ戻る。地点名、位置、クォータニオン、YAML の git revision を全 run で
固定する。

## 4. 評価指標と計算規約

### 4.1 時刻対応と座標整合

1. 推定 pose の header stamp を基準に、同じ run の真値を対応付ける。
2. 真値は `/tf` の `iss_body <- body` のみから生成する。GNC の目標 pose、
   `/gnc/trajectory_setpoint`、SLAM ごとの `ground_truth_path` を独立した別真値として
   グラフへ混在させない。
3. 真値サンプル間は位置を線形補間し、姿勢を quaternion SLERP で補間する。
4. 補間区間外の pose、または最近傍真値との時刻差が 20 ms を超える pose は集計しない。
5. SLAM の camera pose は使用した外部パラメータで body pose へ変換してから評価する。
6. SLAM map と `iss_body` の整合は最初の有効 pose で SE(3) 整列する。Sim(3) による
   scale 最適化や、結果を見た後の再整列は禁止する。

### 4.2 必須指標

時刻 `t_i` の位置誤差と姿勢誤差を次で定義する。

```text
position_error_i [mm]
  = 1000 * ||p_est(i) - p_truth(i)||_2

attitude_error_i [deg]
  = 2 * acos(clamp(|dot(q_est(i), q_truth(i))|, 0, 1)) * 180 / pi

ATE_RMSE [mm]
  = sqrt(mean(position_error_i^2))
```

|分類|報告する値|
|---|---|
|位置誤差 [mm]|RMSE、median、p95、max、final|
|姿勢誤差 [deg]|RMSE、median、p95、max、final|
|絶対軌道誤差 [mm]|ATE RMSE|
|追跡成立性|有効 pose 数、評価時間、時間カバー率、最大 pose 間隔|
|追跡異常|初期化失敗、tracking lost、reset、relocalization の回数と時刻|

位置 RMSE と ATE RMSE は同じ定義になるため、表では「位置誤差」の代表値と
「ATE RMSE」を重複して別計算しない。位置誤差欄を各時刻誤差の統計、ATE 欄を
その RMSE として明確に表記する。

### 4.3 地点ごとの誤差

地点到着時の一サンプルだけでは振動や時刻差の影響を受けるため、各 goal の成功後に
5 秒間静止し、到着後の最後の 3 秒を地点評価窓とする。窓内について次を記録する。

|地点|位置誤差 RMSE [mm]|位置誤差 p95 [mm]|姿勢誤差 RMSE [deg]|有効 pose 数|判定|
|---|---:|---:|---:|---:|---|
|例: `nav_entry`|||||valid / invalid|

goal が abort/cancel、静定しない、評価窓に有効 pose がない場合は数値を `N/A` とし、
理由を判定欄へ書く。0 や直前値で補完してはならない。

### 4.4 CSV記録仕様

今回の簡易実験では、各runの`${RESULT_ROOT}`へ次の4つのCSVを保存する。

|CSVファイル|生成時期|必須|保存内容|
|---|---|---|---|
|`trajectory_errors.csv`|ライブ計測中|必須|推定pose、同時刻の真値pose、位置・姿勢誤差、時刻差、有効判定|
|`waypoints.csv`|ライブ計測中|必須|地点順、goal開始・到着時刻、地点評価窓、goal結果|
|`events.csv`|ライブ計測中|必須|初期化、tracking lost、reset、TF欠損、入力停止などの異常・状態変化|
|`input_health.csv`|ライブ計測中、1秒周期|必須|入力・推定fps、左右stamp差、TF取得可否、GSORB depth健全性|

実験後、上記CSVから次の3つの集計CSVを生成する。

|CSVファイル|生成時期|保存内容|
|---|---|---|
|`run_summary.csv`|各run終了後|全区間の位置・姿勢統計、ATE、有効pose数、時間カバー率、採否|
|`waypoint_summary.csv`|各run終了後|各地点評価窓の位置・姿勢誤差と有効pose数|
|`comparison_summary.csv`|全4 run終了後|方式・パターンごとの結果一覧。今回は各条件1回、再現性未評価と記載|

したがって、1 runでライブ保存するCSVは4ファイル、後処理後は
`run_summary.csv`と`waypoint_summary.csv`を加えた6ファイルになる。
`comparison_summary.csv`は実験全体に対して1ファイル作成する。

bagを保存しなくても表とグラフを生成できるよう、`trajectory_errors.csv` は最低限次の列を
持つ。位置は`iss_body`座標系、位置誤差はmm、姿勢誤差はdegに統一する。

```text
stamp_ns, elapsed_s, method, segment,
estimate_x_m, estimate_y_m, estimate_z_m,
estimate_qx, estimate_qy, estimate_qz, estimate_qw,
truth_x_m, truth_y_m, truth_z_m,
truth_qx, truth_qy, truth_qz, truth_qw,
position_error_mm, attitude_error_deg,
truth_time_diff_ms, valid, exclusion_reason, tracking_state
```

`valid=false`の行も削除せず、`exclusion_reason`へTF欠損、時刻差超過、tracking lostなどの
理由を保存する。同じstampを重複記録せず、CSVの先頭行には必ずヘッダを書く。

地点別集計用の`waypoints.csv`は最低限次の列を持つ。

```text
waypoint, sequence_index, goal_start_stamp_ns, arrival_stamp_ns,
evaluation_start_stamp_ns, evaluation_end_stamp_ns, result
```

`events.csv`は最低限次の列を持つ。

```text
stamp_ns, elapsed_s, event_type, severity, details
```

`event_type`にはSLAM初期化、tracking lost、reset、relocalization、TF欠損、画像停止、
左右同期drop、depth無効を記録できるようにする。クォータニオンは正規化後の値を保存する。

`input_health.csv`は最低限次の列を持つ。GSORBだけに存在する値はORB runでは空欄または
`N/A`とし、0として扱わない。

```text
stamp_ns, elapsed_s, left_fps, right_fps, imu_fps,
estimate_fps, stereo_time_diff_ms, tf_available,
depth_fps, depth_valid_ratio, csv_write_ok
```

### 4.5 省略できるデータと最小構成

必須の表とグラフだけを作る場合、次のデータは保存しなくてもよい。

- rosbag、raw左右画像、CameraInfo、IMU、depth、PointCloud、SLAMの累積Path
- PLY、Gaussian model、特徴点、map points、RViz表示データ
- CPU/GPU使用率、メモリ使用量（自己位置精度だけを評価する場合）
- `position_error_mm`（推定XYZと真値XYZから後処理で再計算できる）
- `sequence_index`（`waypoints.csv`を地点順に書き込む場合）
- `goal_start_stamp_ns`（到着後の地点誤差だけを評価する場合）
- `segment`（resetが一度もなく、reset発生runを全体無効にする場合）
- `events.csv`と`input_health.csv`（グラフ生成だけなら省略可能。ただし今回は軌跡欠損の
  原因を記録するため保存必須）
- `run_metadata.json`（グラフ生成だけなら不要。ただし同一条件の証明に必要なので保存を推奨する）

必須グラフ・表を生成できる最小の`trajectory_errors.csv`は次である。

```text
stamp_ns, elapsed_s, method,
estimate_x_m, estimate_y_m, estimate_z_m,
truth_x_m, truth_y_m, truth_z_m,
attitude_error_deg, truth_time_diff_ms, valid
```

この最小構成では位置誤差とATEをXYZから再計算し、姿勢誤差はライブ計算済みの
`attitude_error_deg`を使用する。姿勢誤差を後から再計算・検証する場合は、推定と真値の
クォータニオン8列を省略してはならない。

地点別グラフを作るための最小`waypoints.csv`は次である。

```text
waypoint, arrival_stamp_ns, evaluation_start_stamp_ns,
evaluation_end_stamp_ns, result
```

省略可否をまとめると次のとおりである。

|データ|全区間の表・時系列誤差|XYZ軌跡|地点別誤差|異常原因分析|
|---|---:|---:|---:|---:|
|推定・真値XYZ|必須|必須|必須|有用|
|姿勢誤差角|必須|不要|必須|有用|
|推定・真値quaternion|計算済み姿勢誤差があれば不要|不要|同左|推奨|
|`waypoints.csv`|不要|不要|必須|推奨|
|`events.csv`|不要|不要|不要|今回必須|
|`input_health.csv`|不要|不要|不要|今回必須|
|rawセンサbag|不要|不要|不要|詳細な事後解析時のみ有用|

本実験では容量への影響が小さいため、正式記録は4.4節の完全CSVを推奨する。最小構成を
使う場合は、後から姿勢誤差の再計算やtracking lostの原因確定ができない制約を報告書へ
明記する。

## 5. 事前準備

### 5.1 ビルドと端末共通設定

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  orbslam3 gsorb_ros2 intball2_stereo slam_iss_alignment \
  sobits_intball2_gnc intball2_programs \
  --symlink-install --parallel-workers 1
source install/setup.bash
```

各端末で同じ `ROS_DOMAIN_ID` を使う。ライブシミュレータと隔離してはいけない。

### 5.2 照明条件の固定

シミュレータ起動後、GNC と SLAM を起動する前に別端末で照明を生成する。

```bash
ros2 run intball2_programs spawn_lights
```

実際のパッケージ名と実行名は `intball2_programs` / `spawn_lights` である。
`intball_programs` / `spawn_light` ではない。コマンドは常駐し、正常終了時に生成した照明を
削除する。シミュレータを再起動しない同一セッション内では停止せず、パターン間のシミュレータ
再起動時には一度終了し、新しいシミュレータ起動後に同じコマンドで作り直す。照明名、個数、
起動ログを実験記録へ残す。照明が途中で消えたrunは無効とし、同じ条件で再実験する。

### 5.3 GNC の起動と設定

GNC が未起動の場合だけ起動する。多重起動を避ける。

```bash
ros2 launch sobits_intball2_gnc gnc_bringup.launch.py
ros2 launch sobits_intball2_gnc guidance.launch.py
```

```bash
ros2 param set /guidance_node guidance.motion_profile fast
ros2 param set /guidance_node guidance.attitude_reference_mode face_travel
ros2 param set /guidance_node guidance.pre_align true
ros2 param set /guidance_node guidance.align_at_arrival true

ros2 param get /guidance_node guidance.motion_profile
ros2 param get /guidance_node guidance.attitude_reference_mode
ros2 param get /guidance_node guidance.pre_align
ros2 param get /guidance_node guidance.align_at_arrival
```

### 5.4 入力と真値の確認

```bash
ros2 topic echo /clock --once
ros2 topic hz /camera_right/image_raw
ros2 topic hz /camera_left/image_raw
ros2 topic hz /imu/imu
ros2 run tf2_ros tf2_echo iss_body body
ros2 action info /gnc/move_to
```

`iss_body <- body` が更新されない場合は試験を開始しない。左右画像の物理的な割当は、
ORB-SLAM3 では `/camera_right/image_raw` を左、`/camera_left/image_raw` を右とする。

### 5.5 同一条件チェックリスト

各 run の開始前に次を確認し、一項目でも異なる場合は開始しない。

- simulator、world、ロボットモデル、spawn pose、乱数 seed が同じ。
- `spawn_lights` が同じライト構成で継続動作している。
- GNC の4パラメータ、地点 YAML、地点列、到着後待機時間が同じ。
- simulator、ORB-SLAM3、GSORB-SLAM、GNC、設定ファイルの git revision が同じ。
- カメラ解像度、fps、左右割当、CameraInfo、IMU topic が同じ。
- 両方式で左右画像の同期許容値が同じ。暫定値を使う場合も全 run で変更しない。
- 対象 SLAM だけを起動し、RViz、他方の SLAM、不要な高負荷処理を停止している。
- 同じ PC/GPU、電源設定、`ROS_DOMAIN_ID` を使い、十分な空き容量がある。
- 開始地点への移動は計測外とし、到着・静定後にSLAMとライブCSV評価器を開始する。

条件変更が必要になった場合は途中の run だけを変更せず、新しい条件 ID で両方式・両パターンを
最初から取り直す。

### 5.6 パターン間の完全再起動

パターン1の全runが終了した後、パターン2を開始する前にシミュレータと関連ノードを完全に
再起動する。これにより、前パターンの速度・姿勢、GNC内部状態、TFキャッシュ、SLAM map、
同期キュー、CPU/GPUメモリ状態を持ち越さない。

終了順は次とする。

1. ライブCSV評価器を正常終了し、CSVがflushされたことを確認する。
2. 試験対象SLAMを終了する。
3. GNCの`guidance.launch.py`、`gnc_bringup.launch.py`を終了する。
4. `spawn_lights`を`Ctrl+C`で正常終了し、照明を削除する。
5. シミュレータを終了する。
6. 残存ノードがないことを確認する。

```bash
ros2 node list
```

再起動順は次とする。

1. シミュレータを同じworld、モデル、spawn pose、乱数seedで起動する。
2. `/clock`、左右カメラ、IMU、`iss_body <- body` TFの更新を確認する。
3. `ros2 run intball2_programs spawn_lights`を起動し、同じ照明構成を確認する。
4. GNCを起動し、4つの固定パラメータを再設定・再確認する。
5. 5.7節の準備完了確認で停止し、ユーザーの入力を待つ。
6. 「準備完了」入力後、6.1節からパターン2を開始する。

再起動前後でworld、照明、GNC設定、地点YAML、ソフトウェアrevisionを変更しない。起動確認に
失敗した場合はパターン2を開始せず、原因を解消して再度最初から再起動する。

### 5.7 ユーザーによる準備完了確認

5.1～5.5節の事前準備がすべて完了したら、実験を開始せずに一度停止する。次の項目を確認して
結果をユーザーへ報告する。

- ビルドと環境のsourceが完了している。
- シミュレータ、照明、GNCが起動している。
- GNCの4つの固定パラメータが規定値である。
- 左右画像、IMU、`/clock`、`iss_body <- body` TFが更新されている。
- 対象外のSLAM、RViz、不要な高負荷プロセスが停止している。
- ライブCSV評価器とCSV描画ツールの事前検証が成功している。
- 実験ID、保存先、run数、実行する方式とパターンが確定している。

報告後、ユーザーがチャットへ次の文字列を入力するまで、開始地点への移動、SLAM起動、
CSV計測、GNC goal送信を行わない。

```text
準備完了
```

「準備完了」を受け取った後に6節へ進む。確認前に異常や条件差が見つかった場合は、修正内容を
報告して再確認し、以前の「準備完了」を流用しない。

パターン1終了後に5.6節の完全再起動を行った場合も、パターン2開始前に同じチェックを実施し、
ユーザーから改めて「準備完了」が入力されるまで待機する。

## 6. 1 run の実行順序

今回は簡易計画のため、各`方式 × シナリオ`で`run01`だけを実行する。実験途中で一部条件だけ
run02を追加しない。パターン1の2 runを完了してから5.6節の完全再起動を行い、その後に
パターン2の2 runを実施する。

実行順は次に固定する。

1. パターン1 / ORB-SLAM3 Stereo+IMU
2. パターン1 / GSORB-SLAM RGB-D
3. シミュレータ、照明、GNCを完全再起動して再度「準備完了」を待つ
4. パターン2 / ORB-SLAM3 Stereo+IMU
5. パターン2 / GSORB-SLAM RGB-D

同一パターン内でも方式を切り替える前に、記録器とSLAMを終了し、シミュレータを規定の
初期状態へ戻して開始地点へ計測外移動する。前方式のSLAM map、Path、同期キューを
次方式へ持ち越さない。

### 6.1 シミュレータのリセットと開始地点への移動（計測外）

1. 前 run の SLAM、ライブCSV評価器、RViz が終了していることを確認する。
2. シミュレータを規定の初期状態へ戻す。
3. 2 節の GNC パラメータを再設定し、値を保存する。
4. 試験対象外の状態で開始地点へ移動する。

パターン 1:

```bash
ros2 run sobits_intball2_gnc move_to_client near_dock
```

パターン 2:

```bash
ros2 run sobits_intball2_gnc move_to_client jaxa_A
```

action 成功後、5 秒以上静止し、`tf2_echo` で開始地点の真値と姿勢を確認する。この移動中は
評価CSVを記録せず、SLAMも起動しない。

開始地点へ到着したら、SLAM起動前にrun固有の実験IDと保存先を決める。これらは
SLAM端末とライブCSV評価端末の両方で同じ値を設定する。

```bash
export EXP_ID=realtime_<scenario>_<method>_run01_<YYYYMMDD_HHMMSS>
export RESULT_ROOT=~/colcon_ws/src/ORB_SLAM3_ROS2/evaluation_results/${EXP_ID}
mkdir -p "${RESULT_ROOT}"
```

### 6.2 試験対象 SLAM のライブ起動

ORB-SLAM3 Stereo+IMU の場合:

```bash
ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo-inertial use_sim_time:=true \
  rectify:=false equalize:=false \
  left_topic:=/camera_right/image_raw right_topic:=/camera_left/image_raw \
  imu_topic:=/imu/imu imu_msg_type:=ib2 \
  map_frame_id:=orbslam3_map \
  max_stereo_time_diff:=0.10 max_image_pair_buffer:=5 \
  iss_alignment:=false \
  rviz:=false map_gui:=false
```

GSORB-SLAM RGB-D の場合:

```bash
ros2 launch gsorb_ros2 gsorb_rgbd_intball2.launch.py \
  use_sim_time:=true \
  start_stereo_depth:=true start_rgb_resize_relay:=true \
  sync_max_interval_s:=0.10 \
  map_frame_id:=gsorb_rgbd_map \
  iss_alignment:=false \
  rviz:=false save_ply:=false
```

`save_ply:=false` は全 GSORB run で必須とする。`dataset_name` と
`ply_output_directory` は指定せず、Gaussian PLY と 3DGS 互換 PLY のどちらも作成しない。

`0.10 s` は現シミュレータの左右 stamp 差に対応する暫定値である。正式条件では左右 stamp
差を測定し、両方式で同じ許容値（目標 `0.02 s` 以下）を使う。ライブ試験なので
ORB の `max_image_pair_buffer` はオフライン再生用の `5000` ではなく既定相当の `5` とする。

SLAM 入力と出力 topic が更新されることを確認する。ORB-SLAM3 Stereo+IMU は静止中に
慣性初期化が完了しない場合があるため、「起動後に pose がない」だけで移動前に run を中止
しない。計測CSVはSLAM起動直後から記録し、初期化に要した時間も成立性として残す。

### 6.3 生CSV計測の開始

実験 ID の例は `realtime_<scenario>_<method>_run01_<YYYYMMDD_HHMMSS>` とする。
6.1節で設定した保存先へ、両方式共通のライブCSV評価器で次を保存する。

|生ファイル|内容|
|---|---|
|`slam_path_messages_raw.csv`|Pathメッセージの受信時刻、frame、長さ、reset検出情報|
|`slam_poses_raw.csv`|SLAM Pathへ新規追加された未整列の位置・姿勢と元stamp|
|`truth_tf_raw.csv`|`/tf`に配信された未加工の`iss_body <- body`位置・姿勢と元stamp|
|`waypoint_events_raw.csv`|waypointおよび評価イベントtopicの受信時刻と文字列|
|`tracking_state_raw.csv`|GSORB tracking state topicの受信時刻と値|
|`slam_diagnostics_raw.csv`|ORB-SLAM3が出力するtracking state、map ID、IMU初期化、BA1/BA2の未加工診断文字列|
|`raw_metadata.json`|方式、パターン、topic、件数、開始・終了時刻|

計測中は真値整列、時刻対応付け、誤差計算、除外判定を行わない。SLAMの生Path poseと
`/tf`の直接transformを値を変更せずCSVへ保存する。累積Pathを毎回全行保存すると容量が
二次的に増えるため、各Pathメッセージの長さを保存した上で、新規追加poseだけを保存する。
これらは本評価器が消費するpose列を損失なく再現できる。

生CSV計測では`iss_alignment:=false`としてライブ整列ノードを起動しない。座標整列は
計測終了後に生CSVから行い、最初の有効poseで1回だけ求めた変換をrun終了まで固定する。
Path reset後も真値による再整列は行わず、raw Pathの長さ減少からreset区間を復元する。
reset後の座標の飛びは誤差へ反映し、そのrunは連続追跡失敗として扱う。

現時点の `odom_eval.py` はORB専用で、真値も `/nav/true/navigation` 固定であるため本試験には
使用しない。また `plot_localization_bag.py` はbagを必要とする。両方式共通の生CSV記録器、
オフライン評価器、CSV描画ツールを使用し、10秒の静止事前記録で動作確認できるまでは
正式実験を開始しない。事前記録では終了後に`raw_metadata.json`を確認し、
`raw_pose_count > 0`かつ`truth_tf_count > 0`であることを必須とする。

SLAMの起動後、別端末で次を実行する。`method`はORB-SLAM3では`orbslam3_stereo_imu`、
GSORB-SLAMでは`gsorb_rgbd`、`scenario`は`pattern1`または`pattern2`とする。

```bash
ros2 run slam_iss_alignment record_localization_raw_csv.py --ros-args \
  -p use_sim_time:=true \
  -p output_dir:="${RESULT_ROOT}" \
  -p method:=<method> -p scenario:=<scenario> \
  -p path_topic:=<ORBなら/orbslam3/path、GSORBなら/gsorb_rgbd/path> \
  -p truth_parent_frame:=iss_body -p truth_child_frame:=body
```

開始地点で記録を開始した直後は、到着マーカーを送って開始地点の評価窓を作る。

```bash
ros2 topic pub --once /slam_eval/waypoint_event std_msgs/msg/String \
  "{data: 'ARRIVAL:<開始地点>:success'}"
```

raw画像、CameraInfo、IMU、depth、Path、`/tf` のbagは記録せず、`ros2 bag record` は
起動しない。生CSVにより座標整列、真値時刻対応、誤差式、集計、グラフは再計算できるが、
画像同期、特徴抽出、SLAM内部状態は再実行できない。この制約を実験報告へ明記する。

記録開始時刻を実験ノートへ書き、開始地点で 10 秒静止してから最初の計測内 goal を送る。
この静止区間の最後の 3 秒を、パターン 1 の `near_dock`、パターン 2 の `jaxa_A` の
地点別評価窓として扱う。

### 6.4 経路の実行

各コマンドは一つずつ実行する。action 成功と真値の静定を確認し、到着後 5 秒待ってから
次の地点へ進む。goal の開始時刻、完了時刻、結果を実験ノートへ残す。

各`move_to_client`の直前に`START`、成功直後に`ARRIVAL`を同じ地点名で送る。失敗時は
`success`を`failed`へ変更する。

```bash
ros2 topic pub --once /slam_eval/waypoint_event std_msgs/msg/String \
  "{data: 'START:<地点名>'}"
# 対応する move_to_client を実行
ros2 topic pub --once /slam_eval/waypoint_event std_msgs/msg/String \
  "{data: 'ARRIVAL:<地点名>:success'}"
```

パターン 1:

```bash
ros2 run sobits_intball2_gnc move_to_client nav_entry
ros2 run sobits_intball2_gnc move_to_client inspection_entry_3
```

パターン 2:

```bash
ros2 run sobits_intball2_gnc move_to_client jaxa_B
ros2 run sobits_intball2_gnc move_to_client jaxa_A
ros2 run sobits_intball2_gnc move_to_client jaxa_C
ros2 run sobits_intball2_gnc move_to_client jaxa_A
ros2 run sobits_intball2_gnc move_to_client jaxa_D
ros2 run sobits_intball2_gnc move_to_client jaxa_A
ros2 run sobits_intball2_gnc move_to_client jaxa_E
ros2 run sobits_intball2_gnc move_to_client jaxa_A_roll30
ros2 run sobits_intball2_gnc move_to_client jaxa_A_yaw30
ros2 run sobits_intball2_gnc move_to_client jaxa_E_pitch30
```

最後の地点でも10秒静止する。その後、生CSV記録器、SLAMの順に正常終了する。
GSORB 終了時に PLY 保存メッセージや `GaussianModel*.ply` が生成されていないことを確認する。

### 6.5 記録の健全性確認

```bash
ls -lh "${RESULT_ROOT}"
wc -l "${RESULT_ROOT}/slam_poses_raw.csv" \
  "${RESULT_ROOT}/truth_tf_raw.csv" \
  "${RESULT_ROOT}/waypoint_events_raw.csv"
```

次を確認する。

- `slam_poses_raw.csv` に開始地点から終了地点までの生poseが存在する。
- `truth_tf_raw.csv` に同じ計測時間帯の`iss_body <- body`が存在する。
- `waypoint_events_raw.csv` に規定順序の全地点イベントがある。
- `raw_metadata.json`のpose数、truth数、reset数が0や欠損でない。
- ORB-SLAM3では`slam_diagnostics_raw.csv`のmap IDが計測中に一つであり、`inertial_ba2=true`を計測開始前に確認する。
- GSORB はRGBとdepthが継続し、同期dropが許容範囲内である。
- 起動ログに tracking lost、reset、例外、時刻巻き戻りがない。

## 7. 後処理と成果物

計測終了後、生CSVから派生評価ディレクトリを作る。生CSVは上書きせず、整列方法、
時刻対応付け、閾値、誤差式に問題があった場合は派生ディレクトリだけを削除して再生成する。
派生した`trajectory_errors.csv`、`waypoints.csv`、`events.csv`を入力し、
`run_summary.csv`、`waypoint_summary.csv`、
次のグラフを生成する。全4 run終了後に各runの`run_summary.csv`をまとめて
`comparison_summary.csv`を生成する。
位置とATEはライブCSVの時点からmm、姿勢はdegで保存し、後処理で単位変換しない。

run終了後の初回整列のみの評価と集計・描画は次で実行する。

```bash
ros2 run slam_iss_alignment evaluate_localization_raw_csv.py "${RESULT_ROOT}"
ros2 run slam_iss_alignment plot_localization_csv.py \
  "${RESULT_ROOT}/evaluation_initial_only"
```

オフライン評価器は最初の有効poseで1回だけ真値座標へ整列し、以後はresetがあっても
変換を固定する。真値との最近傍時刻差の既定上限は20 msであり、生CSVを変更せず後から
変更できる。この保存方式で再評価できるのは座標整列、同期、誤差指標、グラフである。
SLAMそのものの画像同期や特徴抽出をやり直すには画像・IMU・depthが必要であり、CSVだけでは
再実行できない。

### 7.1 表の生成

|成果物|入力|集計内容|
|---|---|---|
|run別評価表|`trajectory_errors.csv`の`valid=true`行|位置誤差と姿勢誤差のRMSE、median、p95、max、final、ATE RMSE|
|地点別評価表|上記CSV + `waypoints.csv`|各地点評価窓の位置RMSE・p95、姿勢RMSE、有効pose数|
|成立性表|上記CSV + `events.csv`|有効pose数、TF対応率、最大pose間隔、lost/reset回数、時間カバー率|
|方式比較表|各runの`run_summary.csv`|ORB-SLAM3 Stereo+IMUとGSORB-SLAM RGB-Dの値、採否|

位置RMSEとATE RMSEは同じ式なので、同じ値を異なる計算結果のように扱わない。ATE欄には
位置誤差系列のRMSEであることを明記する。簡易計画の1 runでは再現性未評価、標準計画の
2 runでは2値とrun間差を報告する。

### 7.2 グラフの生成

必須グラフは次のとおりとする。すべてで真値を赤、ORB-SLAM3 を青、GSORB-SLAM を橙とし、
位置軸・位置誤差軸は mm 表示へ統一する。

1. XYZ 3D 軌跡図: 同じ run の `/tf` 真値と推定軌跡。
2. 必要に応じて XY、XZ、YZ 投影図: 3 軸のずれを確認する。
3. 地点ごとの誤差折れ線: 横軸を地点順、位置 RMSE [mm] と姿勢 RMSE [deg] は別図。
4. 時間ごとの誤差折れ線: 経過時間に対する位置誤差 [mm] と姿勢誤差 [deg] は別図。
5. XYZ 時系列: 経過時間に対する真値・推定値の X/Y/Z。各 run の真値を一度だけ描く。

|グラフ|使用するCSV列|
|---|---|
|XYZ 3D軌跡、XY/XZ/YZ投影|推定・真値のXYZ|
|時間ごとの位置誤差|`elapsed_s`, `position_error_mm`, `valid`|
|時間ごとの姿勢誤差|`elapsed_s`, `attitude_error_deg`, `valid`|
|地点ごとの誤差|誤差列 + `waypoints.csv`の地点評価窓|
|XYZ時系列|`elapsed_s`, 推定・真値のXYZ|

無効行は誤差統計へ含めず、時間グラフ上では線を接続せず欠損区間として表示する。軌跡図では
真値を赤、ORB-SLAM3を青、GSORB-SLAMを橙とし、全runで同じ軸方向、単位、凡例を使う。

地点別集計は `waypoints.csv` の到着時刻と評価窓を使用する。地点イベントが欠けたrunを
最終結果として完了扱いにしない。

ORB と GSORB は別のライブ飛行なので、二方式の推定軌跡を一つの真値線へ重ねない。
方式間を一枚にまとめる場合は、run ごとに自身の `/tf` 真値を用いた誤差曲線を比較するか、
軌跡図を同じ軸範囲の別パネルにする。

### 7.3 bagを保存しないことによる制約

CSVに必要な推定値・真値・地点時刻が保存されていれば、上記の表とグラフはbagなしで生成できる。
一方、実験後に画像、IMU、depth、TFを再生して再同期・再計算することはできない。そのため、
ライブ評価中にCSVをflushし、真値対応率、時刻差、入力fps、同期drop、tracking状態を監視する。
必須列の欠損や異常を検出した場合はそのrunを継続して正式結果にせず、原因を記録して同一条件で
再実験する。

## 8. 実験時間と保存容量

### 8.1 見積もりの根拠

raw stereoを含む従来bagは約4.4～4.8 GiB/minを消費した。CSV方式では画像、depth、IMU、
累積Pathを保存せず、1 poseにつき数百byteの数値行だけを保存する。30 pose/s、11分、
500 byte/行と仮定しても主CSVは約10 MBである。metadata、イベント、グラフ、ログを含め、
計画値は1 run当たり50 MB、全体には十分な余裕を持たせる。

### 8.2 標準8 runと簡易4 runの計画値

|計画|計測時間|実験操作時間|後処理込み合計|保存容量目安|
|---|---:|---:|---:|---:|
|**今回: 簡易4 run（各条件1回）**|25～31 min|0.8～1.2 h|1.3～2.2 h|約200 MB、2 GiB確保|
|標準: 8 run（各条件2回）|50～62 min|1.5～2.4 h|2.3～3.9 h|約400 MB、2 GiB確保|

時間には1 run当たり5～10分のシミュレータ初期化、開始地点への移動、SLAM起動、健全性確認を
含む。無効runの再試験は含まない。CSV評価器の実装・事前検証時間も別途必要である。

各run終了後に次を実行し、実容量を記録する。

```bash
du -sh "${RESULT_ROOT}"
wc -l "${RESULT_ROOT}/trajectory_errors.csv"
```

最初のrunをpilotとして行数、欠損率、実容量を確認する。想定を超えて増える場合は、画像や
Pathを誤って保存していないか確認してから次のrunへ進む。

## 9. 最終比較表

各 run の表:

|シナリオ|方式|run|位置 RMSE [mm]|位置 p95 [mm]|姿勢 RMSE [deg]|姿勢 p95 [deg]|ATE RMSE [mm]|有効 pose|時間カバー率 [%]|採否|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
||||||||||||

標準計画の2 runでは各指標の2値、平均、run間の絶対差、最小、最大をまとめる。2点だけの
標準偏差を方式の安定性の根拠に使わない。簡易計画の1 runでは集計値をそのまま示し、
再現性は未評価と明記する。無効runを数値の平均へ含めず、理由を併記する。

## 10. 軌跡が取れなかった場合の記録

軌跡なし、途中欠損、極端な飛びが発生しても run を削除しない。次の様式で原因を残す。

|項目|記録内容|
|---|---|
|症状|軌跡 0 pose、途中まで、断続、ジャンプ、姿勢のみ異常など|
|発生区間|地点間、sim time、wall time|
|直接理由|SLAM 初期化失敗、tracking lost、reset、topic 停止、同期 drop など|
|原因候補|画像特徴不足、motion blur、左右時刻差、depth 欠損、IMU 不足、TF 不在、処理落ちなど|
|根拠|launchログ、ライブ診断値、tracking state、`/stereo/timing`、CSV行数・欠損率|
|影響|全 run 無効 / 当該区間無効 / 地点値のみ N/A|
|再試験条件|変更する一項目と、維持する固定条件|

原因を推測だけで確定しない。例えば「pose がない」場合は、入力 topic なし、左右同期不成立、
ORBのIMU初期化未完了、GSORBのdepth不成立、プロセス停止をログ、ライブ診断値、CSV行数で順に
切り分ける。原因不明の場合は `unknown` とし、取得できた証拠を添える。

## 11. run の採否基準

次をすべて満たす run を精度比較へ採用する。

- GNC の固定 4 パラメータと地点列が規定どおりである。
- 計測が開始地点到着後に始まり、終了地点後の静止区間まで記録されている。
- 推定と真値が同じ run、同じ時刻区間から得られている。
- 真値対応後の評価時間が、最初の移動開始から最後の地点評価窓までの 90 % 以上である。
- 対応 pose 間に 5 秒を超える欠落がない。
- tracking lost または reset 後の異なる map を一つの連続軌跡として集計していない。
- goal の abort/cancel、TF 欠損、時刻巻き戻りがない。

不成立 run は `invalid` として保存し、理由を報告する。軌跡が取れなかった方式を表から
消さず、数値欄を `N/A` として失敗率に含める。
