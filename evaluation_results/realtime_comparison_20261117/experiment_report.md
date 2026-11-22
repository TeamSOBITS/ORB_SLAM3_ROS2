# ORB-SLAM3 / GSORB-SLAM リアルタイム簡易評価結果

## 実験条件

2026-11-17 に、ORB-SLAM3 Stereo+IMU と GSORB-SLAM RGB-D を各パターン1回ずつ、合計4 run実施した。事前bagの再生およびrosbag記録は行わず、推定poseと同時刻の `/tf`（`iss_body <- body`）をライブCSVへ保存した。GSORBは全runで `save_ply:=false` とし、PLYを生成していない。

|項目|値|
|---|---|
|GNC motion profile|`fast`|
|姿勢参照|`face_travel`|
|pre-align / arrival align|`true` / `true`|
|反復回数|各方式・各パターン1回|
|位置・ATE単位|mm|
|姿勢単位|deg|
|保存形式|CSV、集計CSV、PNGのみ（bag・PLYなし）|

## 全区間結果

|方式|パターン|位置MAE [mm]|姿勢MAE [deg]|ATE RMSE [mm]|姿勢RMSE [deg]|時間カバー率 [%]|最大pose間隔 [s]|判定|
|---|---|---:|---:|---:|---:|---:|---:|---|
|ORB-SLAM3 Stereo+IMU|1|20.579|0.148|34.433|1.240|99.895|0.300|開始時reset後に追跡成立|
|GSORB-SLAM RGB-D|1|466.277|8.039|1038.625|16.928|99.346|5.600|追跡出力はあるが終盤で発散|
|ORB-SLAM3 Stereo+IMU|2|3.370*|0.224*|154.003*|3.596*|99.624|0.367|連続resetのため精度値は採用不可|
|GSORB-SLAM RGB-D|2|649.760|46.676|1215.509|79.227|99.500|12.682|後半で大幅発散、長いpose欠損あり|

MAEは、各有効サンプルの絶対誤差の算術平均である。位置誤差・姿勢誤差は非負の絶対量として記録しているため、箱ひげ図の赤いひし形（算術平均）と同じ値になる。

`*` ORBパターン2は「Not enough motion」「bad IMU flag」によるmap resetが実験中ずっと反復した。resetごとに先頭poseで再整列されるため、表のMAEおよびRMSEは連続軌跡の精度を表さない。最大位置誤差12,893 mm、最大姿勢誤差179.97 degも発生しており、このrunは連続追跡不成立として無効とする。

## パターン別所見

### パターン1

- ORB-SLAM3は静止開始時にIMU初期化不足によるresetが発生したが、移動開始後にVIBAが成立した。最終位置誤差は61.79 mm、最終姿勢誤差は0.265 degだった。
- GSORB-SLAMは追跡状態を出力し続けたものの、`inspection_entry_3` の位置RMSEは2384.01 mm、姿勢RMSEは42.65 degまで発散した。

### パターン2

- 規定経路 `A -> B -> A -> C -> A -> D -> A -> E -> A_roll30 -> A_yaw30 -> E_pitch30` のGNC goalは、両方式ともすべて成功した。
- ORB-SLAM3は全区間でmap resetを反復し、安定した単一軌跡を取得できなかった。主因はIMU初期化に必要な運動不足判定とbad IMU flagである。
- GSORB-SLAMは開始直後の `jaxa_A` と `jaxa_B` では位置誤差が数mmだったが、その後に発散した。全区間の最終位置誤差は1549.97 mm、最終姿勢誤差は151.69 degだった。
- GSORB runでは `jaxa_A_yaw30` の一回限りの地点イベントがCSV評価器へ届かなかった。移動と推定軌跡は記録されたが、評価窓を後付けせず、この地点の地点別値をN/Aとする。

## 時間と容量

4 runの計測CSV上の合計評価時間は1031.664秒（約17分12秒）。保存容量は合計約6.2 MBである。

|run|評価時間 [s]|保存容量|
|---|---:|---:|
|ORB パターン1|190.132|1.8 MB|
|GSORB パターン1|177.100|908 KB|
|ORB パターン2|352.733|2.5 MB|
|GSORB パターン2|311.699|988 KB|

これはSLAM・GNCの起動、開始地点への計測外移動、後処理時間を含まない。今回は各条件1回のみの簡易評価であるため、平均、標準偏差、再現性、失敗率は評価できない。

## 生成物

各runの `results/` に次を生成した。

- `run_summary.csv`：全区間の位置・姿勢誤差、ATE、時間カバー率
- `waypoint_summary.csv`：地点評価窓の位置・姿勢誤差
- `trajectory_xyz.png`：推定と同一run真値のXYZ軌跡
- `trajectory_xyz_truth_centered_large.png`：真値範囲を表示中心にした大型・等スケールXYZ軌跡
- `trajectory_xyz_translation_only_truth_centered_large.png`：パターン2の並進区間（`jaxa_A`～`jaxa_E`）だけを表示した真値中心の大型XYZ軌跡
- `waypoint_errors.png`：地点ごとの誤差
- `position_error_time.png`、`attitude_error_time.png`：時間ごとの誤差
- `position_error_time_readable.png`：パターン2の中央95%を見やすくした位置誤差時系列（既存図とは別）
- `xyz_time.png`：XYZ成分の時系列

比較結果ディレクトリには、ORB-SLAM3とGSORB-SLAMの誤差分布を比較する
`pattern1_slam_error_boxplots.png`と`pattern2_slam_error_boxplots.png`も保存した。
位置・姿勢で誤差の桁が大きく異なるため、箱ひげ図の縦軸は対数表示としている。
ひげは全データの最小値～最大値、黒線は中央値、赤いひし形は平均値を示す。

方式ごとに別のライブ飛行を行ったため、ORBとGSORBの推定を別runの単一真値線へ重ねていない。

## 結論

今回の1回試験では、パターン1のORB-SLAM3だけが初期化後に実用的な連続追跡を示した。GSORB-SLAMは両パターンで発散し、ORB-SLAM3のパターン2はIMU map reset反復により評価不成立だった。比較を確定するには、ORBのIMU初期化条件とGSORBのRGB-D同期・最適化警告を修正したうえで、全条件を同一条件IDで再取得する必要がある。
