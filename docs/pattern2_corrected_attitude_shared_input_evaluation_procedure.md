# Pattern 2 再実験手順：並進と姿勢変更を分離した共有入力bag評価

作成日: 2026-11-20  
対象: ORB-SLAM3 Stereo+IMU、ORB-SLAM3 Stereo、GSORB-SLAM RGB-D

## 1. 目的

従来のPattern 2では、XYZ並進にも `face_travel`、`pre_align`、`align_at_arrival` を設定していた。この設定では移動方向へ機体姿勢を変更するため、XYZを「並進のみ」として評価できない。

本手順では、次を厳密に分離する。

|動作区分|姿勢変更用パラメータ|意図|
|---|---|---|
|XYZ並進 (`jaxa_A`、`B`、`C`、`D` 間)|`fixed` / `false` / `false`|姿勢を変えず、位置だけを移動する|
|Roll / Pitch / Yaw|`face_travel`、`pre_align=true`、`align_at_arrival=true` を設定する|指定姿勢への変更を含めて評価する|

回転の順番は従来の **Roll → Yaw → Pitch** ではなく、必ず **Roll → Pitch → Yaw** とする。

計測は一度のライブ飛行で共有入力bagを取得し、そのbagを各SLAMへ**逐次再生**して行う。これにより、各方式で入力画像・IMU・真値・時刻列を完全に同一にし、同時実行による計算資源競合を避ける。

本試験が重視するのはリアルタイム移動時の自己位置推定である。したがって、全方式をまず**通常速度（1.0倍）**で再生・評価し、その結果の表とグラフを作成する。0.25倍再生は通常速度の結果を確認した後、処理余裕の影響を調べる必要があると判断して作業者が明示的に指示した場合にだけ実行する。0.25倍の結果を通常速度の主結果へ混在させない。

## 2. 固定条件と禁止事項

|項目|条件|
|---|---|
|GNC motion profile|`fast`|
|照明|全飛行で `ros2 run intball2_programs spawn_lights` の同一構成|
|真値|bagの `/tf` にある `iss_body <- body`|
|計測開始|`jaxa_A` 到着・静定後|
|SLAMと真値|真値TFをSLAMへ入力・補正に使用しない|
|評価整列|最初の有効poseから固定SE(3)を一回のみ求める|
|禁止|尺度補正、軌跡全体フィット、reset後の真値再アラインメント|
|保存しないもの|PLY、PointCloud、累積Path、SLAM map、raw画像bag|

### 2.1 時刻・軌跡の表示規約

- 評価時刻の原点は、`jaxa_A` で計測を開始した地点イベントの時刻とする。全ての時系列図の横軸は、その時刻を **`Time from measurement start [s]`** とし、必ず `0 s` から表示する。
- `/clock`、真値TF、SLAM pose、地点イベントは、同じ共有bag内のheader stampで記録する。受信時刻やPC時刻を横軸に混在させない。
- 3D軌跡には、評価区間の真値とSLAM推定値を、同じ開始時刻から終了時刻まで重ねて表示する。開始・終了・各goalを明示する。
- 真値またはSLAM poseが存在しない区間を直線・前値・補間推測で埋めない。欠損は軌跡・時系列の空白、表の`N/A`、イベント理由として残す。
- 描画前に、真値TF、SLAM pose、開始/到着イベントが0件ではないこと、開始時刻以降の軌跡があること、全時系列の最小横軸値が`0 s`であることを検証する。

`guidance.attitude_reference_mode`、`guidance.pre_align`、`guidance.align_at_arrival` は直接上書きの状態を保持し得る。そのため、**本飛行を開始する前にシミュレータとGNCを再起動する**。さらに、`fast`プロファイルであっても直接上書きが残る場合があるため、XYZ開始前に必ず `fixed / false / false` を明示設定・確認する。

## 3. 正しい地点列

```text
計測外: 任意の初期地点 -> jaxa_A

計測内・並進のみ:
jaxa_A -> jaxa_B -> jaxa_A
       -> jaxa_C -> jaxa_A
       -> jaxa_D -> jaxa_A

計測内・姿勢変更を許可:
       -> jaxa_A_roll30  -> jaxa_A
       -> jaxa_E_pitch30 -> jaxa_A
       -> jaxa_A_yaw30   -> jaxa_A
```

- `B`、`C`、`D` の前には必ず `jaxa_A` を経由する。
- 回転動作の間にも必ず `jaxa_A` へ戻る。
- `jaxa_E_pitch30` は既存YAMLの地点名をそのまま用いる。YAMLの位置・クォータニオンは飛行前に確認し、全方式で同じrevisionを使用する。
- 各goal成功後は5秒静止する。最終 `jaxa_A` では10秒静止する。

## 4. 事前準備

### 4.1 シミュレータ・GNC・照明

1. 既存のシミュレータ、GNC、SLAM、relay、bag playをすべて停止する。
2. シミュレータとGNCを起動する。
3. 照明を生成する。

```bash
ros2 run intball2_programs spawn_lights
ros2 param set /guidance_node guidance.motion_profile fast
ros2 param get /guidance_node guidance.motion_profile
```

4. `jaxa_A` へ計測外移動する。

```bash
ros2 run sobits_intball2_gnc move_to_client jaxa_A
```

5. 到着・静定を確認する。この時点からbag記録と地点イベントを開始する。

### 4.2 XYZ並進前の姿勢固定設定

本手順のXYZ区間では、`face_travel / true / true` を使用しない。過去の直接上書きを確実に解除し、姿勢を現在値に固定したまま並進するため、次を実行する。

```bash
ros2 param set /guidance_node guidance.attitude_reference_mode fixed
ros2 param set /guidance_node guidance.pre_align false
ros2 param set /guidance_node guidance.align_at_arrival false

ros2 param get /guidance_node guidance.attitude_reference_mode
ros2 param get /guidance_node guidance.pre_align
ros2 param get /guidance_node guidance.align_at_arrival
```

取得結果が順に `fixed`、`false`、`false` であることを確認する。`face_travel / true / true` のままXYZを開始してはならない。以降のXYZ区間では、この3値を変更しない。

## 5. 共有入力bagの取得

SLAMは起動しない。圧縮画像、CameraInfo、IMU、真値TF、clock、地点イベントのみを記録する。

```bash
ros2 bag record --storage mcap --compression-mode file --compression-format zstd \
  /camera_left/image_raw/compressed /camera_right/image_raw/compressed \
  /camera_left/camera_info /camera_right/camera_info \
  /imu/imu /tf /tf_static /clock /slam_eval/waypoint_event \
  -o ~/slam_eval/shared_pattern2_corrected_attitude_input_20261120
```

環境でtopic名が異なる場合は、記録前に `ros2 topic list` と `ros2 topic type` で確認する。raw画像topicを追加しない。

各地点について、移動開始の直前と到着成功直後に `/slam_eval/waypoint_event` を記録する。これにより、後段で動作別のMAE/RMSEを切り分けられる。

## 6. 飛行手順

### 6.1 XYZ並進（姿勢を固定）

以下を順番どおりに実行する。各コマンドの成功後に5秒待機し、次のコマンドへ進む。

```bash
ros2 run sobits_intball2_gnc move_to_client jaxa_B
ros2 run sobits_intball2_gnc move_to_client jaxa_A
ros2 run sobits_intball2_gnc move_to_client jaxa_C
ros2 run sobits_intball2_gnc move_to_client jaxa_A
ros2 run sobits_intball2_gnc move_to_client jaxa_D
ros2 run sobits_intball2_gnc move_to_client jaxa_A
```

この区間では `fixed / false / false` を維持し、`face_travel`・`pre_align=true`・`align_at_arrival=true` を設定してはならない。移動中に意図しない姿勢変化を観測した場合は、以降を続けず、GNC設定値・地点YAML・イベント時刻を記録してrunを無効とする。

### 6.2 姿勢変更区間（Roll → Pitch → Yaw）

XYZ並進が完了し `jaxa_A` で静定してから、初めて以下を設定する。

```bash
ros2 param set /guidance_node guidance.attitude_reference_mode face_travel
ros2 param set /guidance_node guidance.pre_align true
ros2 param set /guidance_node guidance.align_at_arrival true

ros2 param get /guidance_node guidance.attitude_reference_mode
ros2 param get /guidance_node guidance.pre_align
ros2 param get /guidance_node guidance.align_at_arrival
```

取得結果が順に `face_travel`、`true`、`true` であることを確認してから、次を実行する。各到着後に5秒静止する。

```bash
# Roll
ros2 run sobits_intball2_gnc move_to_client jaxa_A_roll30
ros2 run sobits_intball2_gnc move_to_client jaxa_A

# Pitch
ros2 run sobits_intball2_gnc move_to_client jaxa_E_pitch30
ros2 run sobits_intball2_gnc move_to_client jaxa_A

# Yaw
ros2 run sobits_intball2_gnc move_to_client jaxa_A_yaw30
ros2 run sobits_intball2_gnc move_to_client jaxa_A
```

最後の `jaxa_A` で10秒静止してからbag記録を停止する。

## 7. SLAMごとの逐次再生（通常速度を先行）

共有bag取得後はシミュレータとGNCを停止する。ORB-SLAM3 Stereo+IMU、ORB-SLAM3 Stereo、GSORB-SLAM RGB-Dを同時に起動しない。各方式でbagを先頭から**通常速度（`--rate 1.0`）**で再生し、最新poseと未加工真値TFのみをCSVへ保存する。

|方式|SLAM入力|CSV `method`|補足|
|---|---|---|---|
|ORB-SLAM3 Stereo+IMU|左右画像、CameraInfo、`/imu/imu`|`orbslam3_stereo_imu`|`iss_alignment:=false`|
|ORB-SLAM3 Stereo|左右画像、CameraInfoのみ|`orbslam3_stereo`|IMU未購読を確認|
|GSORB-SLAM RGB-D|左右画像、CameraInfoから構成するRGB-D|`gsorb_rgbd`|`save_ply:=false`|

各runの記録器は次の形式とする。

```bash
ros2 run slam_iss_alignment record_localization_raw_csv.py --ros-args \
  -p use_sim_time:=true \
  -p output_dir:=<RESULT_ROOT> \
  -p method:=<METHOD> \
  -p scenario:=pattern2_corrected_attitude \
  -p path_topic:=<SLAM_PATH_TOPIC> \
  -p save_path_messages:=false \
  -p truth_parent_frame:=iss_body \
  -p truth_child_frame:=body
```

bag再生終了後、記録器を先に正常終了し、次にSLAM、画像relayの順に停止する。CSVの `raw_metadata.json` で、pose、truth TF、地点イベントの件数が0でないことと、reset数を確認する。

通常速度の再生例:

```bash
ros2 bag play <SHARED_PATTERN2_BAG> --clock --rate 1.0
```

3方式分の通常速度再生が終了したら、ただちに8節の検証・表・グラフ作成を行う。**この時点では0.25倍再生を開始しない。**

### 7.1 0.25倍再生（明示指示がある場合のみ）

通常速度の結果から、入力処理余裕や出力継続性の影響を追加で確認する必要がある場合だけ、作業者が「0.25倍再生を行う」と指示する。その場合も3方式を同時に起動せず、同じ共有bagを先頭から各方式へ逐次再生する。

```bash
ros2 bag play <SHARED_PATTERN2_BAG> --clock --rate 0.25
```

0.25倍のCSV・表・図は、通常速度の出力先と別ディレクトリへ保存し、ファイル名・表題・凡例に`rate025`を含める。通常速度の主結果を上書きしない。

## 8. 通常速度の評価・採否

- 回転順、XYZ時に姿勢パラメータを未設定とした事実、GNC/YAML revision、bag名・SHA256をrun metadataへ記録する。
- 図と表は、同一bagの `iss_body <- body` を真値として使用する。
- `X/Y/Z` は並進区間、`Roll/Pitch/Yaw` は姿勢変更区間として別々にMAE・RMSEを集計する。
- Yaw/Pitchなどで真値の対応時刻がない場合は `N/A` とし、補間範囲外を推測で埋めない。
- 3方式で有効poseの時刻が異なる場合は、各方式の全有効時刻での精度と、共通時刻集合での精度を分けて報告する。
- 通常速度で3方式のCSVがそろったら、先に表・グラフを生成する。再生速度比較の図表は、0.25倍を実施した場合だけ追加する。

### 8.1 描画前チェック

|確認項目|合格条件|不合格時の扱い|
|---|---|---|
|真値軌跡|`truth_tf_raw.csv`に開始から終了までの有効TFがある|欠損区間を記録し、補完せず`N/A`|
|SLAM軌跡|`slam_poses_raw.csv`に開始後のposeがある|0件なら当該方式・区間を失敗として記録|
|地点列|全goalの開始・到着イベントが順序どおりにある|欠落した動作を表・図で明示|
|時系列の原点|全図の横軸が0 s開始|評価器のelapsed時刻を開始イベント基準で再計算|
|時間対応|真値とSLAMの対応が閾値内|外挿せず、そのサンプルを除外理由付きで保持|

「軌跡がしっかり取れている」とは、線を見栄えよく連続化することではなく、真値・SLAMともに実測サンプルと地点イベントが評価区間をカバーしていることを意味する。欠損があれば隠さず結果として報告する。

## 9. 実験開始ゲート

以下がすべて満たされるまで実験を始めない。

- [ ] シミュレータとGNCを再起動した
- [ ] `motion_profile=fast` を確認した
- [ ] XYZ開始前に姿勢用3パラメータが `fixed / false / false` であることを確認した
- [ ] `jaxa_A` 到着・静定後にbag記録を開始する
- [ ] 地点イベントを全goalの開始・到着に記録する
- [ ] 回転の順序が Roll → Pitch → Yaw である
- [ ] 共有bagは圧縮画像・CameraInfo・IMU・TF・clock・イベントのみを保存する
- [ ] 逐次再生時にSLAMを同時起動しない
- [ ] PLYを生成・保存しない
- [ ] まず全方式を`--rate 1.0`で再生し、表・グラフを作成する
- [ ] 0.25倍再生は明示指示がある場合のみ行い、通常速度の結果を上書きしない
- [ ] 時系列図の横軸が計測開始から`0 s`であることを確認する
