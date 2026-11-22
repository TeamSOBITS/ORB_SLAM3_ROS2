# Pattern 2 corrected-attitude — ORB-SLAM3 Stereo+IMU (run05)

## 評価条件

- 入力: `shared_pattern2_corrected_attitude_input_20261120` を 1.0 倍で再生。
- 推定器: ORB-SLAM3 Stereo+IMU。
- 真値は共有bagの `/tf` にある `iss_body <- body` を、`base <- iss_body` と `base <- body` から評価時に構成した。真値はSLAMノードへ入力していない。
- 初回の時刻同期サンプルでのみSE(3)を固定整列した。スケール補正、軌跡全体フィット、map reset後の再整列は行っていない。
- `path_reset_count = 0`。全12区間に開始・到着イベントがあり、表の全行を評価できた。
- 到着イベントのうち、再生開始直後に `/clock` 未受信でPC時刻となった3件は、共有bag内のイベント時刻と周囲の有効なシミュレータ時刻だけで補正した。TF・真値・SLAM推定値を用いた対応付けではない。

## 動作別誤差

| Motion | MAE POS. [mm] | MAE ATT. [deg] | RMSE POS. [mm] | RMSE ATT. [deg] | Status |
|---|---:|---:|---:|---:|---|
| Y translation (A <-> B) | 0.80 | 0.04 | 0.93 | 0.04 | OK |
| X translation (A <-> C) | 1.31 | 0.06 | 1.36 | 0.06 | OK |
| Z translation (A <-> D) | 2.20 | 0.10 | 2.27 | 0.10 | OK |
| Roll rotation (+phi) | 2.15 | 0.08 | 2.22 | 0.08 | OK |
| Pitch rotation (+theta) | 1.80 | 0.07 | 1.85 | 0.07 | OK |
| Yaw rotation (+psi) | 2.34 | 0.08 | 2.53 | 0.09 | OK |

## 出力

- `pattern2_orb/trajectory_and_pose_timeseries_paper_style.png`: 3-D軌跡と6自由度時系列。
- `pattern2_orb/trajectory_interactive.html`: インタラクティブ3-D軌跡。
- `pattern2_orb_slam_error_table.png` / `.csv`: 動作別MAE・RMSE表。
- `pattern2_orb/processed_measurements.csv`: 評価に用いた時刻対応済みデータ。推定値の補正データではない。
