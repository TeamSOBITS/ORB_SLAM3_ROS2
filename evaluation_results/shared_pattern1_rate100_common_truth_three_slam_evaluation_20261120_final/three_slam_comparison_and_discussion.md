# Pattern 1: ORB-SLAM3 Stereo / Stereo+IMU / GSORB-SLAM 比較と考察

## 結論

同一のPattern 1共有bagを通常速度（1.0倍）で用い、同一の共有bag由来真値と同一評価器で比較した。**位置精度はORB-SLAM3 Stereo+IMUが2区間および全区間で最良**だった。全区間の位置MAEはStereo+IMUが **5.84 mm**、Stereoが **18.03 mm**、GSORB-SLAM RGB-Dが **406.72 mm** である。

姿勢精度については、Stereo単独が全区間で **0.141 deg**、Stereo+IMUが **0.204 deg** であり、今回の入力ではStereo単独の方が小さい。一方、GSORB-SLAM RGB-Dは第2区間で大きく逸脱し、位置MAE **1051.98 mm**、姿勢MAE **31.08 deg** となった。

従って、Pattern 1においても「Stereo+IMUは位置精度を明確に改善したが、姿勢精度まで一律に改善したとは言えない」というPattern 2と整合した傾向が得られた。

## 比較条件

| 項目 | 条件 |
|---|---|
| ルート | `near_dock → nav_entry → inspection_entry_3` |
| 入力 | `shared_pattern1_input_20261119_013000` を各方式へ逐次再生 |
| 再生速度 | 1.0倍。3方式の同時実行はしていない。 |
| 真値 | 同じ共有bag `/tf` の `base <- iss_body` と `base <- body` から、評価時に `iss_body <- body` を構成 |
| 座標整列 | 最初の同期サンプルで固定した初期SE(3)整列1回のみ |
| 禁止処理 | 真値のSLAM入力、尺度補正、軌跡全体フィット、reset後の真値再整列 |
| 時刻対応 | 最大500 msの範囲で位置線形補間・姿勢SLERP。外挿はしない。 |

真値は誤差計算専用であり、ORB-SLAM3およびGSORB-SLAMへ入力していない。各方式の未加工pose CSVと、共有bagから直接抽出した同一真値TFを用いた。

## 動作別の結果

| Motion | Stereo MAE POS. [mm] | Stereo+IMU MAE POS. [mm] | GSORB MAE POS. [mm] | Stereo MAE ATT. [deg] | Stereo+IMU MAE ATT. [deg] | GSORB MAE ATT. [deg] |
|---|---:|---:|---:|---:|---:|---:|
| near_dock → nav_entry | 21.35 | **2.16** | 27.41 | **0.088** | 0.122 | 1.387 |
| nav_entry → inspection_entry_3 | 13.06 | **11.37** | 1051.98 | **0.220** | 0.329 | 31.081 |
| Overall motion | 18.03 | **5.84** | 406.72 | **0.141** | 0.204 | 12.380 |

| Motion | Stereo RMSE POS. [mm] | Stereo+IMU RMSE POS. [mm] | GSORB RMSE POS. [mm] | Stereo RMSE ATT. [deg] | Stereo+IMU RMSE ATT. [deg] | GSORB RMSE ATT. [deg] |
|---|---:|---:|---:|---:|---:|---:|
| near_dock → nav_entry | 28.80 | **2.55** | 39.80 | **0.095** | 0.138 | 2.180 |
| nav_entry → inspection_entry_3 | 14.91 | **12.91** | 1576.45 | **0.252** | 0.346 | 43.497 |
| Overall motion | 24.20 | **8.39** | 959.71 | **0.175** | 0.243 | 26.522 |

## 考察

### ORB-SLAM3 Stereo+IMU

- 修正済み実装で再生し直した結果、推定3,150件、評価に有効なpose 2,053件、map reset 0回、最終pose 451.267秒を確認した。旧Pattern 1 Stereo+IMU結果にあった有効区間不足を解消した。
- 位置MAEはStereo単独に対して、第1区間で約90%、第2区間で約13%、全体で約68%小さい。特に`near_dock → nav_entry`でIMU融合の位置拘束が強く表れた。
- 姿勢MAEはStereo単独より大きい。IMU融合の位置改善と、IMUノイズ・時刻同期・外部キャリブレーション・バイアス推定による姿勢差を分けて検証する必要がある。今回の1回の再生だけで原因を断定しない。

### ORB-SLAM3 Stereo

- 姿勢MAEは2区間とも3方式中最小であり、画像特徴からの姿勢追跡は安定している。
- 位置MAEはStereo+IMUより大きく、特に第1区間では約21 mmである。視覚のみの方式では、奥行き・特徴対応・局所最適化の誤差が位置に蓄積しやすいと考えられる。

### GSORB-SLAM RGB-D

- 第1区間の位置MAEは27.41 mmであるが、第2区間では約1.05 mまで増大した。map resetは0回であるため、評価器が真値でリセット後に補正した結果ではない。
- これは第2区間で推定軌跡が真値から大きく乖離したことを示す。深度推定品質、RGB-D入力同期、カメラ座標変換、追跡・最適化パラメータを、画像およびtracking stateと併せて切り分ける必要がある。
- この結果はGSORB-SLAM一般の性能ではなく、この実装・設定・共有bag入力における結果として扱う。

## 比較上の注意

- 3方式は同一bag入力と共通真値を使っているため、別ライブ走行を比較するより公平である。
- 有効pose数はStereo+IMU 2,053件、Stereo 2,066件、GSORB 251件で異なる。欠損を補間していないため、サンプル数の違い自体を精度優劣として解釈しない。
- 各方式1回の再生結果である。統計的な優位性を示すには、複数回の反復再生と平均・分散（または信頼区間）が必要である。
- GSORB-SLAM RGB-DはORB-SLAM3のステレオ入力とはセンサ様式・内部処理が異なる。そのため、ここでは実運用上の方式比較をしており、アルゴリズム部分だけを独立させた比較ではない。

## 出力ファイル

- `pattern1_orb/trajectory_and_pose_timeseries_paper_style.png`: ORB-SLAM3 Stereo+IMU。
- `pattern1_stereo/trajectory_and_pose_timeseries_paper_style.png`: ORB-SLAM3 Stereo。
- `pattern1_gsorb/trajectory_and_pose_timeseries_paper_style.png`: GSORB-SLAM RGB-D。
- `pattern1_*_slam_error_table.csv` / `.png`: 各方式の動作別MAE・RMSE表。
