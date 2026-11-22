# Int-Ball2におけるGSORB-SLAM／ORB-SLAM3自己位置推定の比較評価手順

## 1. 目的

Int-Ball2シミュレータで同じ移動シナリオを実行し、次の2方式の自己位置推定をシミュレータ真値と比較する。

- ORB-SLAM3 stereo
- GSORB-SLAM stereo

移動には`move_relative`を使用する。評価対象は最初の有効SLAM poseを真値へ合わせた後の相対軌跡精度、追跡継続性、処理性能とする。SLAMのmap原点は任意なので、初期位置を真値へ合わせずに算出した絶対位置誤差とは区別する。

## 2. 現在のプログラムで検証できるか

### 結論

**条件付きで可能である。** 現状のプログラムには、両SLAMの推定Path、シミュレータ真値、初期位置合わせ済みPathを可視化・記録する経路がある。一方、両方式に共通の数値評価CSVを生成し、ATE/RPE、追跡率、処理時間を自動集計する評価器はまだない。

| 項目 | 現在の状態 | 判定 |
| --- | --- | --- |
| Int-Ball2の相対移動 | `move_relative`が`ctl/command_ros2`へbody座標系の相対目標を送信する | 利用可能 |
| ORB-SLAM3推定軌跡 | `/orbslam3/odom`、`/orbslam3/path` | 利用可能 |
| GSORB-SLAM推定軌跡 | `/gsorb_stereo/odom`、`/gsorb_stereo/path` | 利用可能 |
| シミュレータ真値 | `iss_body <- body` TF、または`/nav/true/navigation` | 利用可能。ただし実行時に更新を確認する |
| 初期位置合わせ済み軌跡 | 両launchの`slam_iss_alignment`が`aligned_body_path`と`ground_truth_path`を出力する | RViz比較・記録が可能 |
| ORB-SLAM3数値評価 | `ros2 run orbslam3 odom_eval.py`が位置・姿勢誤差をCSV出力する | 利用可能 |
| GSORB-SLAM数値評価 | ORB-SLAM3専用評価器はtopic名が固定されており、そのままでは使えない | 共通評価器の追加が必要 |
| ATE/RPE・追跡率の比較表 | 共通集計処理がない | 後処理ツールの追加が必要 |

したがって、第一段階では現行機能で軌跡の目視比較とrosbag記録を行える。定量的な優劣を結論にする前に、ORB-SLAM3とGSORB-SLAMのどちらにも同じ計算を適用する共通評価器を実装する。

### 現行実装の重要な制約

1. ROS 2パッケージ名は`intball2_common`ではなく`intball2_programs`である。実行コマンドは次を使う。

   ```bash
   ros2 run intball2_programs move_relative -x 0.5
   ```

2. `move_relative`の`-r/-p/-w`はdegreeで入力され、内部でradianへ変換される。`x/y/z`はmである。目標は現在の`body`座標系に対する相対目標なので、回転後は同じ`-x`でもISS固定座標上の進行方向が変わる。
3. 現行`CtlCommandClient`はaction goalがacceptされ、結果futureが返れば`True`を返すが、結果の最終ステータスを成功条件として検査していない。`Move Completed.`だけで物理的な目標到達を保証せず、各区間の真値終点も確認する。
4. `slam_iss_alignment`は最初の有効poseを同時刻の真値へ一致させる。このため、先頭の誤差は設計上0であり、その後のドリフト評価である。
5. 現行の共通整列はcamera poseをbody poseへ変換する`Tbc`に同じ既定値を使う。各SLAMが実際に使用する左カメラと外部パラメータが一致していることを評価前に確認する。
6. GSORB RGB-D用`gsorb_rgbd_intball2.launch.py`には現時点でISS整列ノードが含まれない。まずは整列経路が実装済みの`gsorb_stereo.launch.py`を使い、ORB-SLAM3もIMUを使わない`mode:=stereo`として入力条件を近づける。
7. 2方式の同時実行は同一画像を入力できる反面、CPU/GPU/メモリ競合で処理性能と追跡結果を変える可能性がある。精度の正式比較は各方式を単独で、同じrosbag入力から再生する方法を推奨する。`move_relative`を使うライブ試験では、シミュレータを同じ初期状態へ戻し、同じシナリオを方式ごとに反復する。
8. 比較用RVizは確認用であり、RVizを起動した試行の処理時間・CPU/GPU使用率を正式な性能値にしない。性能測定はRVizなしで別に行う。

## 3. 評価項目

### 3.1 必須評価項目

| 分類 | 指標 | 算出方法・単位 |
| --- | --- | --- |
| 軌跡精度 | ATE translation RMSE | 初期SE(3)整列後の推定body位置と同時刻真値の3次元距離、m |
| 軌跡精度 | ATE translation median / 95 percentile / max | 外れ値を含む誤差分布、m |
| 姿勢精度 | ATE rotation RMSE / median / max | 推定body姿勢と真値姿勢の相対回転角、degree |
| 局所精度 | RPE translation / rotation | 1 s間隔、または0.5 m区間の相対運動誤差、m・degree |
| ドリフト | 終点誤差、並進drift率 | 終点位置誤差、`終点誤差 / 真値移動距離 * 100`、m・% |
| 追跡性 | 有効pose率 | 評価対象画像数に対する有効pose数、% |
| 追跡性 | tracking lost回数・合計時間・最長時間 | tracking stateと画像stampから算出、回・s |
| 追跡性 | reset/relocalization回数、回復時間 | Path長減少やtracking state遷移から算出、回・s |
| 時刻品質 | 真値対応率・stamp差 | 許容時間差内で真値と対応できたposeの割合、%・ms |

ATEは絶対座標の初期誤差ではなく、最初の有効poseで6DoF整列した後のドリフトとして報告する。ステレオ方式なので尺度補正は行わない。尺度を最適化するSim(3)整列は、尺度誤差を隠すため正式指標には使わない。

### 3.2 性能・運用評価

| 分類 | 指標 | 備考 |
| --- | --- | --- |
| 処理性能 | 入力fps、出力pose fps | `ros2 topic hz`とbag stampから計測 |
| 遅延 | 画像stampからpose publishまで | シミュレーション時間とwall timeを混同しない |
| 資源使用量 | CPU、RSS、GPU使用率、GPUメモリ | 単独実行で計測。RVizは無効にする |
| 初期化 | 起動から最初の有効poseまで | s、または入力frame数 |
| 再現性 | 同一条件での指標ばらつき | 各方式3回以上、平均と標準偏差を記録 |

### 3.3 補助評価

- RVizでISSモデル、推定body軌跡、真値body軌跡の方向・尺度・frame整合を確認する。
- 静止区間の位置・姿勢jitterを標準偏差で評価する。
- x/y/z並進、yaw/pitch/roll回転、複合6DoF、往復・閉ループを分けて誤差傾向を確認する。
- Gaussian mapや疎点群の地図品質は自己位置精度とは別表にし、同じ指標へ混ぜない。

## 4. 試験条件

方式間で次を固定し、結果と一緒に記録する。

- simulator、ROS 2 workspace、ORB-SLAM3、GSORB-SLAMのrevision
- カメラtopic、解像度、fps、CameraInfo、左右対応、rectification設定
- Vocabulary、YAML、launch引数、乱数seedがあればその値
- シミュレータ初期pose、照明、障害物、背景、移動指令列
- `use_sim_time:=true`、`ROS_DOMAIN_ID`、実行PCとGPU状態
- SLAM単独実行か同時実行か、RVizの有無

推奨する最小シナリオは次のとおりである。

| ID | 内容 | 目的 |
| --- | --- | --- |
| S0 | 20 s静止 | jitter、誤追跡、初期化確認 |
| S1 | body xへ+0.5 m、5 s静止、-0.5 m | 並進誤差と往復閉合 |
| S2 | body yへ+0.5 m、戻る | 横方向並進 |
| S3 | body zへ+0.3 m、戻る | 上下方向並進 |
| S4 | yaw +30 degree、5 s静止、yaw -30 degree | 回転誤差 |
| S5 | x/y/zとyawを組み合わせた閉ループ | 実運用に近い6DoFと累積drift |

安全距離と制御可能範囲に応じて移動量を縮小する。各コマンドは前のaction結果が返り、真値が十分静定してから送る。

## 5. 実行手順

以下では端末ごとに`source`を行う。

### 5.1 共通準備

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

シミュレータを所定のdock初期状態で起動した後、時刻、画像、真値、制御actionを確認する。

```bash
ros2 topic echo /clock --once
ros2 topic hz /camera_right/image_raw
ros2 topic hz /camera_left/image_raw
ros2 topic echo /nav/true/navigation --once
ros2 run tf2_ros tf2_echo iss_body body
ros2 action info /ctl/command_ros2
```

`/nav/true/navigation`が更新されなくても、`iss_body <- body`の時刻付きTFが更新されていれば整列表示は可能である。ただし既存`odom_eval.py`は`/nav/true/navigation`を使うため、その場合は動作しない。

左右画像のstamp差とカメラ割当も確認する。現行launchではInt-Ball2の`cameraR`を物理的な左カメラとして扱い、既定値は次である。

```text
left_topic  = /camera_right/image_raw
right_topic = /camera_left/image_raw
```

### 5.2 ORB-SLAM3試験

端末Aで起動する。性能測定時は`rviz:=false map_gui:=false`とする。

```bash
ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo \
  use_sim_time:=true \
  rviz:=false \
  map_gui:=false \
  iss_alignment:=true
```

端末Bで出力を確認する。

```bash
ros2 topic hz /orbslam3/odom
ros2 topic echo /orbslam3/aligned_body_path --once
ros2 topic echo /orbslam3/ground_truth_path --once
```

`/nav/true/navigation`が流れている場合は、端末Cで既存評価器を起動できる。

```bash
mkdir -p ~/slam_eval/results/orbslam3
ros2 run orbslam3 odom_eval.py --ros-args \
  -p csv_path:=$HOME/slam_eval/results/orbslam3/odom_eval.csv
```

端末Dでbagを記録する。正式比較では画像も記録し、後から両方式へ同一入力を再生できるようにする。

```bash
mkdir -p ~/slam_eval/bags
ros2 bag record -o ~/slam_eval/bags/orbslam3_run01 \
  /clock /tf /tf_static /nav/true/navigation \
  /camera_right/image_raw /camera_left/image_raw \
  /camera_right/camera_info /camera_left/camera_info \
  /orbslam3/odom /orbslam3/path \
  /orbslam3/aligned_body_path /orbslam3/ground_truth_path
```

### 5.3 GSORB-SLAM試験

シミュレータを同じ初期状態へ戻し、ORB-SLAM3試験と同じ環境・指令列にする。端末Aで起動する。

```bash
ros2 launch gsorb_ros2 gsorb_stereo.launch.py \
  use_sim_time:=true \
  rviz:=false \
  save_ply:=false \
  iss_alignment:=true
```

端末Bで出力を確認する。

```bash
ros2 topic hz /gsorb_stereo/odom
ros2 topic echo /gsorb_stereo/tracking_state
ros2 topic echo /gsorb_stereo/aligned_body_path --once
ros2 topic echo /gsorb_stereo/ground_truth_path --once
```

端末Dでbagを記録する。

```bash
ros2 bag record -o ~/slam_eval/bags/gsorb_run01 \
  /clock /tf /tf_static /nav/true/navigation \
  /camera_right/image_raw /camera_left/image_raw \
  /camera_right/camera_info /camera_left/camera_info \
  /gsorb_stereo/odom /gsorb_stereo/path /gsorb_stereo/tracking_state \
  /gsorb_stereo/aligned_body_path /gsorb_stereo/ground_truth_path
```

### 5.4 移動シナリオの実行

bag記録とSLAM初期化を確認してから、別端末で1コマンドずつ実行する。

```bash
# S1: x方向の往復
ros2 run intball2_programs move_relative -x 0.5
# 5 s以上静定し、真値を確認
ros2 run intball2_programs move_relative -x -0.5

# S2: y方向の往復
ros2 run intball2_programs move_relative -y 0.5
ros2 run intball2_programs move_relative -y -0.5

# S3: z方向の往復
ros2 run intball2_programs move_relative -z 0.3
ros2 run intball2_programs move_relative -z -0.3

# S4: yaw方向の往復。単位はdegree
ros2 run intball2_programs move_relative -w 30
ros2 run intball2_programs move_relative -w -30
```

相対指令は各時点のbody frame基準である。並進と回転を混ぜたシナリオでは、コマンド列と実際の真値軌跡を必ず保存する。単純に符号を反転しても、途中で姿勢が変わった場合はISS固定座標上の元位置へ戻るとは限らない。

各試験は次の順で終了する。

1. 最後の指令後に10 s以上静止し、終点jitterを記録する。
2. `ros2 bag record`を`Ctrl+C`で終了し、metadataが保存されたことを確認する。
3. 評価器を終了する。
4. SLAM launchを`Ctrl+C`で終了する。
5. bag名、設定、異常、tracking lostの目視時刻を試験記録へ残す。

### 5.5 計測中の統合RViz確認

ORB-SLAM3とGSORB-SLAMを同時起動して目視比較する場合は、各SLAM launchを`rviz:=false`で起動し、別端末から比較用RVizを1つだけ起動する。

```bash
ros2 launch slam_iss_alignment comparison_rviz.launch.py use_sim_time:=true
```

Fixed Frameは`iss_body`で、既定の色は次のとおり。

| 表示 | 色・状態 |
| --- | --- |
| body真値 | 赤 |
| ORB-SLAM3整列済みbody軌跡 | 水色 |
| GSORB-SLAM整列済みbody軌跡 | 黄 |
| ORB-SLAM3 map points | 水色 |
| GSORB-SLAM current feature points | マゼンタ |
| 両方式のraw camera Path | 初期状態では非表示。診断時だけ有効化 |

両SLAMを同時実行すると計算資源の競合が起きるため、この表示はframe・方向・尺度・tracking lostの一次確認に使う。正式な精度値は同じ入力bagを各方式へ単独再生した試行から算出する。単独試行中も同じ比較用RVizを使用でき、起動している方式のtopicだけが表示される。

## 6. 可視化による一次判定

RVizを使う試行ではFixed Frameを`iss_body`とし、各方式について次を重ねる。

| 方式 | 推定body軌跡 | 真値body軌跡 |
| --- | --- | --- |
| ORB-SLAM3 | `/orbslam3/aligned_body_path` | `/orbslam3/ground_truth_path` |
| GSORB-SLAM | `/gsorb_stereo/aligned_body_path` | `/gsorb_stereo/ground_truth_path` |

開始点が一致し、移動方向・回転方向・尺度が一致することを先に確認する。ここで大きく異なる場合、アルゴリズム精度ではなく、左右カメラ、`Tbc`、poseの逆行列、frame_id、stamp同期の不整合を疑う。

比較用RVizではSLAMのraw map/点群を`iss_body`へ変換するTFにもcamera-to-body取付変換を含める。整列済みbody軌跡は従来どおりbody運動へ変換してから真値へ合わせるため、このTF修正によって数値評価用軌跡は変化しない。

## 7. 定量評価の計算規約

共通評価器を追加するときは、少なくとも次を統一する。

1. SLAM poseと真値は画像stampで対応させ、最近傍の許容差をまず20 msとする。対応率も報告する。
2. SLAMのcamera poseを各方式の正しい`Tbc`でbody poseへ変換する。
3. map segmentごとの最初の有効poseでSE(3)初期整列する。Sim(3)尺度最適化はしない。
4. tracking lost中の補間poseを有効推定として数えない。
5. resetでPathが短くなった場合は別segmentとし、segment数と各長さを報告する。短いsegmentを黙って除外しない。
6. ATE translationとrotation、固定時間または固定距離RPE、追跡率を同じ対応sample集合から計算する。
7. CSVには最低限、stamp、segment、推定pose、真値pose、並進誤差、回転誤差、tracking state、stamp差を保存する。

既存`odom_eval.py`はこのうちORB-SLAM3の初期整列、位置・姿勢誤差、segment検出の参考実装になる。ただし、現在のRMSEログは並進誤差のみであり、GSORB topic選択、RPE、percentile、追跡率、全segment集計には対応しない。

## 8. 合否判定と結果表

最初の試験ではアルゴリズムの合否閾値を先に固定せず、正常に測定できたかを次で判定する。

- 真値対応率が95%以上
- 最初の有効pose以降に両方式とも有効な軌跡が得られる
- frame、尺度、進行方向が真値と一致する
- reset、tracking lost、欠測が結果に明示される
- 同じ方式の3試行で、ATE/RPEと追跡率のばらつきを説明できる

結果は次の形式で方式別・試行別に残す。

| 方式 | 試行 | ATE pos RMSE [m] | ATE rot RMSE [deg] | RPE 1 s pos [m] | RPE 1 s rot [deg] | 有効pose率 [%] | lost回数 | reset回数 | 平均pose fps |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ORB-SLAM3 | 1 |  |  |  |  |  |  |  |  |
| GSORB-SLAM | 1 |  |  |  |  |  |  |  |  |

## 9. 次に必要な実装

正式な数値比較の前に、既存`odom_eval.py`を次のいずれかの形で共通化する。

- 推奨: `path_topic`、`tracking_state_topic`、`truth_source`、`csv_path`、`Tbc`をROS parameter化した共通評価ノードを`slam_iss_alignment`へ追加する。
- 代替: rosbagから両方式のodom/pathと真値を読み、同じ規約でCSV・JSON要約・グラフを生成するoffline evaluatorを追加する。

再現性と方式間の公平性を優先する場合は、ライブ移動でセンサbagを一度取得し、SLAM出力を含めない入力bagを各方式へ同じ再生速度で個別に与えるoffline方式を採用する。
