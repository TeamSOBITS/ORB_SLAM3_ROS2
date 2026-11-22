# ORB-SLAM3 Stereo+IMU と GSORB-SLAM RGB-D の精度比較結果（XYZ確認入力・通常再生）

作成日: 2026-11-19  
評価出力: `shared_input_xyz_verified_paper_style_evaluation_20261119`

## 位置付け

本レポートは、Pattern 2で `jaxa_A -> jaxa_C` の実移動を含むことを確認した共有入力bagを、通常速度で逐次再生して評価した結果である。  
同じPattern 2入力を0.25倍速で再生した後続評価は、別ディレクトリ `shared_input_pattern2_rate025_paper_style_evaluation_20261119` にまとめており、本レポートと数値を混在させない。

## 共通の評価条件

- ORB-SLAM3 Stereo+IMUとGSORB-SLAM RGB-Dは同時実行せず、同一共有入力bagを各SLAMへ逐次再生した。
- Pattern 1: `near_dock -> nav_entry -> inspection_entry_3`
- Pattern 2: `jaxa_A -> B -> A -> C -> A -> D -> A -> A_roll30 -> A -> A_yaw30 -> A -> E_pitch30 -> A`
- 真値は入力bagの `/tf` から `iss_body <- body` として構成した。
- 真値TFはSLAMの入力に使用していない。真値は再生後の誤差計算にのみ使用した。
- 開始付近の1組の対応姿勢で固定SE(3)変換を1回だけ求めた。スケール補正、軌跡全体へのフィット、map reset後の再アラインメントは行っていない。
- 真値と推定値は、最大500 msの真値ブラケット内で位置線形補間・クォータニオンSLERPにより時刻対応した。真値・SLAM出力がない区間は補間していない。

## 指標

- 位置誤差: 真値と推定値の3次元ユークリッド距離 [mm]
- 姿勢誤差: 真値・推定値クォータニオン間の回転角差 [deg]
- MAE: 各時刻の誤差の算術平均
- RMSE: 各時刻の誤差二乗平均平方根

## Pattern 1

| SLAM | 動作 | MAE位置 [mm] | MAE姿勢 [deg] | RMSE位置 [mm] | RMSE姿勢 [deg] | 有効標本数 | 状態 |
|---|---|---:|---:|---:|---:|---:|---|
| ORB-SLAM3 Stereo+IMU | near_dock -> nav_entry | 2.10 | 0.12 | 2.49 | 0.13 | 1170 | OK |
| ORB-SLAM3 Stereo+IMU | nav_entry -> inspection_entry_3 | 6.79 | 0.23 | 7.53 | 0.24 | 778 | OK |
| ORB-SLAM3 Stereo+IMU | 全移動区間 | 3.97 | 0.16 | 5.13 | 0.18 | 1948 | OK |
| GSORB-SLAM RGB-D | near_dock -> nav_entry | 27.41 | 1.39 | 39.80 | 2.18 | 148 | OK |
| GSORB-SLAM RGB-D | nav_entry -> inspection_entry_3 | 1051.98 | 31.08 | 1576.45 | 43.50 | 87 | OK |
| GSORB-SLAM RGB-D | 全移動区間 | 406.72 | 12.38 | 959.71 | 26.52 | 235 | OK |

## Pattern 2（通常再生）

| SLAM | 動作 | MAE位置 [mm] | MAE姿勢 [deg] | RMSE位置 [mm] | RMSE姿勢 [deg] | 有効標本数 | 状態 |
|---|---|---:|---:|---:|---:|---:|---|
| ORB-SLAM3 Stereo+IMU | Y移動 (A <-> B) | 3.32 | 0.11 | 5.41 | 0.16 | 1956 | OK |
| ORB-SLAM3 Stereo+IMU | X移動 (A <-> C) | 3.43 | 0.12 | 4.10 | 0.14 | 514 | OK |
| ORB-SLAM3 Stereo+IMU | Z移動 (A <-> D) | 3.69 | 0.11 | 4.40 | 0.12 | 288 | OK |
| ORB-SLAM3 Stereo+IMU | Roll回転 | 2.68 | 0.12 | 2.85 | 0.12 | 72 | OK |
| ORB-SLAM3 Stereo+IMU | Yaw回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| ORB-SLAM3 Stereo+IMU | Pitch回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| GSORB-SLAM RGB-D | Y移動 (A <-> B) | 45.36 | 2.47 | 95.85 | 7.11 | 341 | OK |
| GSORB-SLAM RGB-D | X移動 (A <-> C) | 100.42 | 2.99 | 134.17 | 4.00 | 59 | OK |
| GSORB-SLAM RGB-D | Z移動 (A <-> D) | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| GSORB-SLAM RGB-D | Roll回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| GSORB-SLAM RGB-D | Yaw回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |
| GSORB-SLAM RGB-D | Pitch回転 | N/A | N/A | N/A | N/A | 0 | 有効poseなし |

## 解釈上の注意

1. N/Aはゼロ誤差ではなく、その動作区間で評価可能なSLAM poseが存在しなかったことを示す。
2. Pattern 2の通常再生では、ORB-SLAM3はYaw/Pitch、GSORB-SLAMはZ/Roll/Yaw/Pitchに有効poseがない。そのため、6動作をまとめた総合平均で両方式を比較してはならない。
3. 比較可能なのは、両SLAMともOKであるY移動とX移動である。Z移動とRoll回転はORB-SLAM3単独の評価結果として扱う。
4. Pattern 2の比較範囲を広げる際は、後続の0.25倍速再生結果を参照する。ただし、再生速度が異なるため、通常再生の結果と同一表に混在させない。

## 成果物

- `pattern1_orb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern1_gsorb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern2_orb/trajectory_and_pose_timeseries_paper_style.png`
- `pattern2_gsorb/trajectory_and_pose_timeseries_paper_style.png`
- 各 `*_slam_error_table.csv` / `.png`
- 各 `pattern*/trajectory_interactive.html`

図中の真値は紫破線、ORB-SLAM3は赤実線、GSORB-SLAMは橙実線である。数値の再生成には `colcon_ws/src/slam_iss_alignment/scripts/create_paper_style_slam_report.py` を使用した。
