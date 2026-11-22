# ORB-SLAM3 Stereo+IMU と GSORB-SLAM RGB-D の精度比較結果

作成日: 2026-11-19  
評価出力: `shared_input_pattern2_rate025_paper_style_evaluation_20261119`

## 目的

同一の記録入力を ORB-SLAM3 Stereo+IMU と GSORB-SLAM RGB-D に**逐次**再生し、シミュレータ真値に対する自己位置・姿勢推定の精度を比較する。

## 比較条件

- 2つのSLAMは同時に実行せず、同一の共有入力bagを各SLAMへ個別に再生した。
- Pattern 1: `near_dock -> nav_entry -> inspection_entry_3`
- Pattern 2: `jaxa_A -> B -> A -> C -> A -> D -> A -> A_roll30 -> A -> A_yaw30 -> A -> E_pitch30 -> A`
- Pattern 2は、`jaxa_A -> jaxa_C` の実移動を含む確認済み入力を0.25倍速で再生した結果である。
- 真値は入力bagの `/tf` から `iss_body <- body` として構成した。
- 真値TFはSLAMへ入力していない。SLAMへの入力は、各方式に必要な画像・カメラ情報・IMUのみである。
- 評価時だけ、開始付近の1組の対応姿勢から固定SE(3)座標変換を1回求めた。スケール補正、軌跡全体のフィット、map reset後の再アラインメントは行っていない。
- 真値との時刻対応は、最大500 msの両側真値サンプルを用いた位置線形補間とクォータニオンSLERPである。真値が存在しない区間の補間・外挿は行っていない。

したがって、本レポートの誤差は「真値に合わせ直したSLAM軌跡」ではなく、初期座標系だけを固定して比較した各SLAMの出力に対する誤差である。

## 指標

- 位置誤差: 同期済み真値と推定値の3次元ユークリッド距離 [mm]
- 姿勢誤差: 真値・推定値クォータニオン間の回転角差 [deg]
- MAE: 各時刻の誤差の算術平均
- RMSE: 各時刻の誤差二乗平均平方根

## Pattern 1 の結果

| SLAM | 動作 | MAE位置 [mm] | MAE姿勢 [deg] | RMSE位置 [mm] | RMSE姿勢 [deg] | 有効標本数 | 状態 |
|---|---|---:|---:|---:|---:|---:|---|
| ORB-SLAM3 Stereo+IMU | near_dock -> nav_entry | 2.10 | 0.12 | 2.49 | 0.13 | 1170 | OK |
| ORB-SLAM3 Stereo+IMU | nav_entry -> inspection_entry_3 | 6.79 | 0.23 | 7.53 | 0.24 | 778 | OK |
| ORB-SLAM3 Stereo+IMU | 全移動区間 | 3.97 | 0.16 | 5.13 | 0.18 | 1948 | OK |
| GSORB-SLAM RGB-D | near_dock -> nav_entry | 27.41 | 1.39 | 39.80 | 2.18 | 148 | OK |
| GSORB-SLAM RGB-D | nav_entry -> inspection_entry_3 | 1051.98 | 31.08 | 1576.45 | 43.50 | 87 | OK |
| GSORB-SLAM RGB-D | 全移動区間 | 406.72 | 12.38 | 959.71 | 26.52 | 235 | OK |

Pattern 1では、ORB-SLAM3の軌跡はm級の移動量に対してmm級の差であるため、3D全体図では真値とほぼ重なって見える。これは真値による追従補正ではない。

## Pattern 2 の結果

| SLAM | 動作 | MAE位置 [mm] | MAE姿勢 [deg] | RMSE位置 [mm] | RMSE姿勢 [deg] | 有効標本数 | 状態 |
|---|---|---:|---:|---:|---:|---:|---|
| ORB-SLAM3 Stereo+IMU | Y移動 (A <-> B) | 3.43 | 0.12 | 5.17 | 0.16 | 3288 | OK |
| ORB-SLAM3 Stereo+IMU | X移動 (A <-> C) | 2.92 | 0.11 | 3.94 | 0.13 | 2055 | OK |
| ORB-SLAM3 Stereo+IMU | Z移動 (A <-> D) | 2.52 | 0.05 | 3.24 | 0.06 | 718 | OK |
| ORB-SLAM3 Stereo+IMU | Roll回転 | 0.87 | 0.04 | 0.92 | 0.04 | 250 | OK |
| ORB-SLAM3 Stereo+IMU | Yaw回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| ORB-SLAM3 Stereo+IMU | Pitch回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| GSORB-SLAM RGB-D | Y移動 (A <-> B) | 11.40 | 0.45 | 17.95 | 0.69 | 801 | OK |
| GSORB-SLAM RGB-D | X移動 (A <-> C) | 141.34 | 6.76 | 215.86 | 10.18 | 397 | OK |
| GSORB-SLAM RGB-D | Z移動 (A <-> D) | 52.82 | 2.48 | 58.39 | 2.78 | 341 | OK |
| GSORB-SLAM RGB-D | Roll回転 | 67.57 | 3.22 | 67.67 | 3.23 | 71 | OK |
| GSORB-SLAM RGB-D | Yaw回転 | 47.52 | 1.58 | 49.41 | 1.71 | 43 | OK |
| GSORB-SLAM RGB-D | Pitch回転 | 42.62 | 2.01 | 42.97 | 2.02 | 143 | OK |

Pattern 2のORB-SLAM3はYaw・Pitch動作区間に、評価可能なSLAM poseが残っていない。この2行はゼロ誤差ではなく**評価不能（N/A）**であり、他の動作と合算した平均値を報告しない。

## 解釈と比較上の注意

1. Pattern 1は、両方式とも同じ共有入力を再生した比較であり、各動作の有効標本に基づいて比較できる。
2. Pattern 2は、Yaw・Pitchに有効出力がないため、ORB-SLAM3の全6動作を通した総合精度をGSORB-SLAMと数値1つで比較してはならない。Y/X/Z移動およびRollについては比較できる。
3. GSORB-SLAMとORB-SLAM3で有効標本数が異なるのは、各SLAMの出力時刻・追跡継続時間が異なるためである。存在しないSLAM出力を推測で補間していない。
4. 3D図・時系列図では、真値を紫破線、ORB-SLAM3を赤実線、GSORB-SLAMを橙実線で示す。SLAM線を前面に描画している。

## 成果物

### Pattern 1

- `pattern1_orb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern1_gsorb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern1_orb_slam_error_table.csv` / `.png`
- `pattern1_gsorb_slam_error_table.csv` / `.png`

### Pattern 2

- `pattern2_orb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern2_gsorb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern2_orb_slam_error_table.csv` / `.png`
- `pattern2_gsorb_slam_error_table.csv` / `.png`
- 各 `pattern*/trajectory_interactive.html`: 操作可能な3D軌跡図

再生成に用いたスクリプトは `colcon_ws/src/slam_iss_alignment/scripts/create_paper_style_slam_report.py` である。
