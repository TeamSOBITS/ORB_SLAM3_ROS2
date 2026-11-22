# Pattern 2 corrected-attitude: 3方式の精度比較と考察

## 結論

同一のPattern 2補正後ルートを共有bagから1.0倍速で逐次再生して比較した結果、**位置精度は ORB-SLAM3 Stereo+IMU が全6動作で最良**だった。位置MAEは **0.80–2.34 mm** であり、Stereo単独の **1.64–10.68 mm**、GSORB-SLAM RGB-Dの **10.15–33.07 mm** より小さい。

一方、**姿勢MAEはStereo単独がY並進以外の5動作で最小**である。Stereo+IMUは位置推定を大きく改善したが、この実験設定では姿勢推定まで一律に改善したとは結論できない。特にZ並進ではStereo+IMUの姿勢MAEが0.10 degで、Stereo単独の0.04 degより大きい。

したがって、本結果から言えることは「この共有入力・この設定・この1回の再生において、IMU融合は位置精度に明確な効果を示した」であり、「全条件でStereo+IMUが姿勢も含めて最良」とは言わない。

## 比較条件

| 項目 | 条件 |
|---|---|
| ルート | Pattern 2 corrected attitude: A↔B（Y）、A↔C（X）、A↔D（Z）、Roll→Pitch→Yaw |
| 入力 | 同一の共有入力bag `shared_pattern2_corrected_attitude_input_20261120` |
| 再生方式 | 各SLAMを逐次・1.0倍速で再生。同時実行はしない。 |
| 比較対象 | ORB-SLAM3 Stereo、ORB-SLAM3 Stereo+IMU、GSORB-SLAM RGB-D |
| 真値 | 共有bagの `/tf` に記録された `base <- iss_body` と `base <- body` から評価時に `iss_body <- body` を構成 |
| 整列 | 測定開始時の最初の同期サンプルで固定した初期SE(3)整列のみ |
| 禁止した処理 | スケール補正、軌跡全体フィット、map reset後の真値再整列、真値のSLAMノード入力 |
| 時刻対応 | 最大500 msの範囲で位置線形補間・姿勢SLERP。外挿はしない。 |

真値は**再生後の誤差計算専用**であり、3方式の自己位置推定処理に真値TFを入力・参照・補正として与えていない。到達イベントでPC時刻となった箇所は、周囲の有効なイベントと`/clock`時刻だけを用いて評価用の時刻軸へ変換した。TF・真値姿勢・SLAM推定値はこの変換に使用していない。

## 動作別の誤差

数値は各動作区間における、位置の3次元ユークリッド距離とクォータニオン回転角差のMAE/RMSEである。太字は各行の最小値を表す。

| Motion | Stereo MAE POS. [mm] | Stereo+IMU MAE POS. [mm] | GSORB MAE POS. [mm] | Stereo MAE ATT. [deg] | Stereo+IMU MAE ATT. [deg] | GSORB MAE ATT. [deg] |
|---|---:|---:|---:|---:|---:|---:|
| Y translation (A ↔ B) | 1.64 | **0.80** | 10.60 | 0.037 | **0.036** | 0.459 |
| X translation (A ↔ C) | 3.77 | **1.31** | 18.92 | **0.052** | 0.057 | 0.862 |
| Z translation (A ↔ D) | 9.08 | **2.20** | 17.28 | **0.042** | 0.100 | 0.604 |
| Roll rotation (+phi) | 4.68 | **2.15** | 7.69 | **0.064** | 0.076 | 0.426 |
| Pitch rotation (+theta) | 10.68 | **1.80** | 10.15 | **0.045** | 0.070 | 0.555 |
| Yaw rotation (+psi) | 10.33 | **2.34** | 33.07 | **0.041** | 0.084 | 1.420 |

| Motion | Stereo RMSE POS. [mm] | Stereo+IMU RMSE POS. [mm] | GSORB RMSE POS. [mm] | Stereo RMSE ATT. [deg] | Stereo+IMU RMSE ATT. [deg] | GSORB RMSE ATT. [deg] |
|---|---:|---:|---:|---:|---:|---:|
| Y translation (A ↔ B) | 1.81 | **0.93** | 13.90 | 0.041 | **0.041** | 0.595 |
| X translation (A ↔ C) | 3.89 | **1.36** | 22.07 | **0.058** | 0.060 | 0.989 |
| Z translation (A ↔ D) | 9.17 | **2.27** | 17.55 | **0.046** | 0.103 | 0.623 |
| Roll rotation (+phi) | 5.53 | **2.22** | 8.92 | **0.068** | 0.081 | 0.438 |
| Pitch rotation (+theta) | 14.94 | **1.85** | 12.90 | **0.051** | 0.072 | 0.656 |
| Yaw rotation (+psi) | 13.86 | **2.53** | 45.59 | **0.048** | 0.092 | 1.952 |

## 考察

### ORB-SLAM3 Stereo+IMU

- Stereo単独に対して位置MAEは、Yで約51%、Xで約65%、Zで約76%、Rollで約54%、Pitchで約83%、Yawで約77%小さい。並進・姿勢操作のどちらでも、位置ドリフトを抑える効果が確認できる。
- Stereo+IMUは実行中にmap resetを起こさず、全12区間の開始・到着イベントが存在した。そのため、真値による再初期化を挟まずに全区間を評価できた。
- 姿勢MAEは0.04–0.10 degと小さいが、Stereo単独より大きい区間が多い。微小重力用に変更したIMU融合は「位置の拘束」を強めた一方、IMUノイズ、時刻同期、外部キャリブレーション、バイアス推定の影響が姿勢に残った可能性がある。今回の結果だけで原因を断定しない。

### ORB-SLAM3 Stereo

- 姿勢MAEは0.037–0.064 degで3方式中もっとも小さい区間が多い。映像特徴が安定しているこの入力では、視覚のみの姿勢推定が十分に機能したと解釈できる。
- ただし位置誤差は動作が後半・複雑になるにつれて増え、Pitch/Yaw動作では10 mm程度まで達した。映像のみでは並進スケール・奥行き方向・特徴追跡誤差の蓄積を受けやすく、IMU融合との差が表れたと考えられる。

### GSORB-SLAM RGB-D

- 3方式中、位置・姿勢とも全動作で最大の誤差だった。特にYaw回転は位置MAE 33.07 mm、姿勢MAE 1.42 degであり、回転時の推定安定性が主要な課題として表れている。
- RGB-D方式の深度品質、RGB-DとTFの時刻同期、カメラ座標系変換、GSORB固有の追跡・最適化パラメータが結果に影響し得る。したがって、この結果を「RGB-D SLAM一般の性能」と拡張解釈せず、この実装・この入力条件における結果として扱う。

## 比較の妥当性と限界

- 3方式は同一bagのカメラ・IMU・TF・イベントを用いた逐次再生であり、入力軌跡とシミュレータ真値は共通である。このため、以前の別ライブ走行同士を比べるより直接的な比較である。
- 各方式で有効な推定サンプル数は異なる。これは各推定器の出力頻度・時刻同期可能なサンプルのみを使用し、欠損区間を補間していないためである。サンプル数の多寡自体を精度優劣とみなしてはいけない。
- 各方式は1回ずつの再生結果である。統計的な優位性を示すには、乱数シード、初期化条件、再生遅延を管理した複数回反復と、平均・分散または信頼区間の提示が必要である。
- ORB-SLAM3 StereoとStereo+IMUはカメラ入力を共有するが、GSORB-SLAM RGB-Dはセンサ様式・内部処理が異なる。これは実運用の方式比較としては意味がある一方、純粋な「最適化アルゴリズムだけ」の比較ではない。

## 参照した成果物

- `pattern2_stereo_slam_error_table.csv`: ORB-SLAM3 Stereo の動作別表。
- `pattern2_orb_slam_error_table.csv`: ORB-SLAM3 Stereo+IMU の動作別表。
- `pattern2_gsorb_slam_error_table.csv`: GSORB-SLAM RGB-D の動作別表。
- 各 `pattern2_*/trajectory_and_pose_timeseries_paper_style.png`: 3-D軌跡と6自由度時系列。
- 各 `pattern2_*/evaluation_metadata.json`: 真値対応、整列方針、有効サンプル数、reset数。
