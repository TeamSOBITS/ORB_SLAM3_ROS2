# stereo / stereo-inertial 自己位置推定の精度比較（2026-09-24）

Int-Ball2 シミュレータ上で、ORB-SLAM3 の `stereo` モードと `stereo-inertial` モードの自己位置推定（`/orbslam3/path`）を、シミュレータの真値 `/nav/true/navigation` と比較した。

## 条件

| 項目 | 内容 |
| --- | --- |
| 起動 | `ros2 launch orbslam3 orbslam3.launch.py mode:=<stereo \| stereo-inertial>`（その他は launch の既定値） |
| 設定 | stereo: `config/stereo.yaml` / stereo-inertial: `config/stereo_imu.yaml`（`IMU.fastInit: 1`） |
| 移動 | `intball2_programs move_relative` を順に実行（出発位置に戻る閉じた動作）:<br>`-x 1.0` → `-x -1.0` → `-w 30.0` → `-y 0.5` → `-y -0.5` → `-w -30.0` → `-x 1.0` → `-x -1.0` |
| 移動量 | 総移動距離 約 5.05 m、出発点からの最大変位 0.99 m、約 115 s |
| 計測 | `ros2 run orbslam3 odom_eval.py`（`docs/stereo_inertial_ib2.md` 5.1 節） |
| 試行回数 | 各モード 1 回 |

評価は各モードで最も長いマップ区間（stereo: 区間 0、stereo-inertial: 区間 1）で行った。stereo-inertial の区間 0（35 姿勢）は、移動前の静止中に `Not enough motion for initializing` でリセットされた区間。

## 結果

| 指標 | stereo | stereo-inertial |
| --- | --- | --- |
| 位置誤差 RMSE | 2.5 mm | 1.4 mm |
| 位置誤差 平均 / 最大 | 2.0 / 7.1 mm | 1.1 / 7.3 mm |
| 終了時（出発点に戻った時点）の位置誤差 | 1.1 mm | 0.2 mm |
| 姿勢誤差 平均 / 最大 | 0.06° / 0.28° | 0.04° / 0.13° |
| 最大誤差 ÷ 総移動距離 | 0.14 % | 0.14 % |
| 出力頻度 | 14.3 回/s | 14.0 回/s |
| 0.5 s を超える出力の途切れ | 7 回、合計 10.5 s、最長 2.4 s | 4 回、合計 14.4 s、最長 7.7 s |
| マップのリセット | なし | 1 回（移動前の静止中） |

- どちらも誤差は数 mm 以内。平均誤差・姿勢誤差は stereo-inertial がやや小さく、最大誤差は同程度。1 回ずつの試行なので、この差は試行ごとのばらつきの範囲の可能性がある。
- 出力の途切れは両モードとも主に y 方向 ±0.5 m の移動中に集中した。途切れの後の誤差はどちらも 2 mm 以下で、推定は正しく復帰している。
- stereo-inertial は IMU 初期化のため起動直後に大きな並進が必要（`docs/stereo_inertial_ib2.md` 6.5 節）。

詳細な数値は `summary.txt`。

## ファイル

| ファイル | 内容 |
| --- | --- |
| `stereo/`, `stereo_inertial/` | 各モードの計測データ |
| `*/odom_eval.csv` | 姿勢ごとの推定値・真値・誤差（列は下記） |
| `*/launch.log` | SLAM の起動ログ（リセット・IMU 初期化などのイベント） |
| `*/eval.log` | `odom_eval.py` のログ（5 秒ごとの RMSE） |
| `summary.txt` | `compare.py` の出力 |
| `trial.sh` | 1 回分の試行（起動 → マップ作成待ち → 計測開始 → 移動 → 停止） |
| `compare.py` | 2 つの CSV の比較 |

`odom_eval.csv` の列:

| 列 | 内容 |
| --- | --- |
| `stamp` | シミュレーション時刻 [s] |
| `segment` | マップ区間の番号（マップのリセットごとに増える） |
| `est_x/y/z` | 推定した機体位置（区間の最初の姿勢で真値に位置合わせ済み、iss_body 座標系）[m] |
| `gt_x/y/z` | 真値の機体位置（iss_body 座標系）[m] |
| `err_trans_m` | 位置誤差 [m] |
| `err_rot_deg` | 姿勢誤差 [deg] |
| `gt_dist_from_start_m` | 区間開始時からの真値の変位 [m] |

## 再現

シミュレータと ROS 2 Bridge を起動した状態で:

```bash
./trial.sh stereo          <出力先>/stereo
./trial.sh stereo-inertial <出力先>/stereo_inertial
python3 compare.py <出力先>/stereo/odom_eval.csv <出力先>/stereo_inertial/odom_eval.csv
```
