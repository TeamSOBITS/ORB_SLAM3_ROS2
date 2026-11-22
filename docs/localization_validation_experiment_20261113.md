# ORB-SLAM3／GSORB-SLAM自己位置推定 検証実験結果（2026-11-13）

## 目的

Int-Ball2シミュレータで`move_relative`による短距離移動を行い、ORB-SLAM3 StereoとGSORB-SLAM Stereoの`iss_body`基準自己位置を真値TFと比較する。また、比較用RViz2、map TF、追跡状態、rosbag記録経路を実データで確認する。

## 実験構成

- ORB-SLAM3: `mode:=stereo`、IMUなし、`iss_alignment:=true`
- GSORB-SLAM: Stereo画像からdepthを生成するRGB-D経路、`processing_scale:=0.25`、`iss_alignment:=true`
- 真値: 画像stampにおける`iss_body <- body` TF
- RViz Fixed Frame: `iss_body`
- 移動: `ros2 run intball2_programs move_relative -x -0.2`
- 性能競合を含む動作確認として、両SLAMと比較RVizを同時起動

## 起動時に判明した問題

GSORB launchの既定値`sync_slop:=0.02`では左右画像が1組も同期しなかった。同時購読で測定した左右画像の最近傍stamp差は、最小約66 ms、中央値約68 ms、最大約100 msだった。

初回GSORB起動では次の状態になった。

- subscriber接続は成立
- tracking state、odom、path、depth previewは0件
- Gaussian数0、tracking処理回数0
- 空mapでの終了時にexit code -11

検証実験では暫定的に`sync_slop:=0.08`へ拡大した。これによりGSORBはmapを初期化し、tracking state=2、odom/path、Gaussian mapを生成した。ただし、時間差の大きい左右画像をStereo depthへ使うため、正式な精度比較条件としては不十分である。

## 初期化・TF確認

両方式で以下を確認した。

- ORB-SLAM3: 新規mapを579点で初期化
- GSORB-SLAM: 新規mapを345点、初期Gaussianを30,337個で初期化
- `orbslam3_map`と`gsorb_map`を`iss_body`へ初期登録
- `/orbslam3/aligned_body_path`、`/gsorb_stereo/aligned_body_path`のframeは`iss_body`
- 比較RVizが両方式のPathとPointCloud2へ接続
- 修正後のmap TFはcamera-to-body取付変換を含む

`/nav/true/navigation`のpose値はISS絶対座標と一致しなかったため、今回の精度計算には使用していない。真値は`slam_iss_alignment`と同じ`iss_body <- body` TFを使用した。

## 復路実験

両SLAMを現在位置で新規初期化した後、body frameの-x方向へ0.2 mを指令した。制御後の真値始終点間距離は約0.1905 mだった。

記録bag:

```text
/home/rg-asus-01/slam_eval/bags/return_20261113_1448
```

- 記録時間: 85.917 s
- サイズ: 1.5 GiB
- 総message数: 22,982
- ORB-SLAM3 odom: 379 messages
- GSORB-SLAM odom: 14 messages
- GSORB tracking state: 全14件がstate 2
- 両方式ともPath reset 0回

### 軌跡誤差

最初の有効poseでSE(3)初期整列済みのbody poseと、同じ画像stampのbody真値を比較した。Sim(3)尺度補正は行っていない。

| 指標 | ORB-SLAM3 | GSORB-SLAM |
| --- | ---: | ---: |
| 対応pose数 | 674 | 90 |
| 真値始終点距離 | 約0.1905 m | 約0.1909 m |
| 位置ATE RMSE | 0.000949 m | 0.045704 m |
| 位置ATE median | 0.000807 m | 0.001570 m |
| 位置ATE 95 percentile | 0.001404 m | 0.075524 m |
| 位置ATE max | 0.005445 m | 0.247775 m |
| 終点位置誤差 | 0.001017 m | 0.046754 m |
| 姿勢ATE RMSE | 0.0576 degree | 1.9386 degree |

位置誤差の分布:

- ORB-SLAM3: 674点中673点が5 mm以下、残り1点も20 mm以下
- GSORB-SLAM: 90点中83点が5 mm以下、1点が20–50 mm、6点が50 mm超

GSORBの終点は真値に対し主に`iss_body`のy方向へ約46 mmずれた。tracking stateは全期間2でresetもないため、この外れはtracking lostとして検出されたものではない。

### rosbagから生成したグラフとデータ

出力先:

```text
/home/rg-asus-01/slam_eval/results/return_20261113_1448
```

- `trajectory_3d.png`: `iss_body`座標系の3次元軌跡（真値と推定値）
- `trajectory_xy.png`: x-y平面の軌跡
- `relative_position_time.png`: 始点基準のx/y/z変位の時系列
- `position_error_time.png`: 位置誤差ノルムとRMSEの時系列
- `rotation_error_time.png`: 姿勢角誤差とRMSEの時系列
- `orbslam3_matched_trajectory.csv`: ORB-SLAM3と真値の対応pose
- `gsorb_matched_trajectory.csv`: GSORB-SLAMと真値の対応pose
- `summary.json`: 各方式の集計指標

再生成コマンド:

```bash
ros2 run slam_iss_alignment plot_localization_bag.py \
  /home/rg-asus-01/slam_eval/bags/return_20261113_1448 \
  -o /home/rg-asus-01/slam_eval/results/return_20261113_1448
```

### GSORB処理解像度200×200／800×800比較

元の復路bagをGSORB単独で再生し、`processing_scale`と対応するカメラ内部パラメータだけを変更した。左右画像の同期許容値は両方とも0.08 s、RVizとPLY保存は無効にした。offline処理遅延へ対応するため、真値整列ノードのTFキャッシュを180 sに設定した。

| 指標 | 200×200 | 800×800 |
| --- | ---: | ---: |
| 初期Gaussian数 | 30,219 | 483,484 |
| GPU最大使用量 | 262 MiB | 2,028 MiB |
| odom出力数 | 9 | 4 |
| 全出力の位置RMSE | 0.1272 m | 0.2119 m |
| 全出力の姿勢RMSE | 6.470 degree | 0.308 degree |

処理周期が異なるため、両方が処理した同一stamp 4点に限定して再比較した。

| 指標（同一4 stamp） | 200×200 | 800×800 |
| --- | ---: | ---: |
| 位置RMSE | 0.0904 m | 0.2119 m |
| 姿勢RMSE | 4.359 degree | 0.308 degree |
| 終点位置誤差 | 0.0564 m | 0.3792 m |

800×800では姿勢角誤差は改善したが、位置推定は悪化した。真値が約0.19 m移動後に停止したのに対し、800×800推定は同じ移動方向へさらに約0.19 mずつ進み、最終的な推定始終点距離は0.571 mとなった。高解像度化だけでは位置精度は改善せず、Gaussian数約16倍、出力数低下、運動モデルまたはGaussian最適化の過走が支配的になった。

結果ファイル:

```text
/home/rg-asus-01/slam_eval/results/gsorb_200_replay_20261113_1529
/home/rg-asus-01/slam_eval/results/gsorb_800_aligned_20261113_1526
```

ただし200×200は9点、800×800は4点しかなく、正式な統計比較には不足する。全入力frameを処理させるにはbag再生速度をGSORBの処理能力以下へ下げるか、frameごとのacknowledgementを行うoffline runnerが必要である。

## 結論

1. 両方式の`iss_body`基準Path、真値Path、map TF、比較RViz、rosbag記録経路は動作した。
2. この短距離復路ではORB-SLAM3は約1 mmの位置ATE RMSEだった。
3. GSORBは通常sampleの中央値が約1.6 mmだった一方、移動中のposeジャンプによりRMSE約45.7 mm、終点約46.8 mmとなった。
4. 現状の結果だけでアルゴリズム本来の優劣を確定してはならない。左右画像stamp差が66–100 msあり、GSORBだけがその画像からStereo depthを生成するため、入力条件が精度を強く制限している。
5. ORB-SLAM3とGSORBの出力頻度にも大差があり、同時実行・RViz・bag記録による資源競合を含む結果である。

## 次の正式比較に必要な条件

1. 左右カメラを同一stampで配信するか、シミュレータ／bridge側で同期を修正する。
2. 入力画像だけを一度bagへ記録し、ORB-SLAM3とGSORBを別々に同じbagから再生する。
3. RVizなしの単独実行で処理fpsと資源使用量を測る。
4. 共通offline evaluatorでATE、RPE、tracking率を同じsample規約から計算する。
5. x/y/z並進、yaw回転、閉ループを各3回以上実施する。

## 補足観察

- 長時間起動したORB-SLAM3では、増え続ける`nav_msgs/Path`をalignment nodeが毎回受けるため、整列Pathの配信が遅延した。正式実験では各試行前にSLAMを新規起動した。
- GSORBのfeature point publisherはBest Effort QoSであり、比較RVizもBest Effortで接続できることを`ros2 topic info -v`で確認した。
- 探索試行のbagは`/home/rg-asus-01/slam_eval/bags/validation_20261113_1445`へ保存した。
