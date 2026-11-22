# GSORB-SLAM特徴点のPointCloud2/RViz2表示 実装手順書

## 1. 目的と対象範囲

GSORB-SLAMで現在処理しているStereoフレームからORB特徴点を取得し、Stereo深度で3D化して`sensor_msgs/msg/PointCloud2`として配信し、RViz2で確認できるようにする。

PointCloud2はXYZ座標が必要なため、初回実装では**現在フレームのORB keypointのうち有効なStereo深度が得られる点**をカメラ姿勢でmap座標へ変換して毎フレーム発行する。これは全期間にわたって蓄積されたMapPoint地図とは異なる。

## 2. 現状調査

- Stereo ROS 2ノードは`System::TrackRGBD()`の返却poseをOdometryへ発行している。
- GSORBの`System`には直近フレームのkeypointを値コピーで返す公開API`GetTrackedKeyPointsUn()`がある。
- `GetTrackedMapPoints()`も存在するが、Tracking実装ではtemporary MapPointを削除する処理がある。raw pointerの有効期間が明確に保証されないため、ROS callbackからのPointCloud2化には使わない。
- Wrapperは既にSGBM深度と`TrackRGBD()`後の`Tcw`を持っている。keypoint pixelと同じ縮小画像上の深度をサンプルし、校正済みintrinsicでカメラ座標へ逆投影し、`Tcw`の逆行列でmap座標へ変換する。
- `System::GetMap()`や全MapPoint取得APIは公開されていない。初回は現フレームの深度付きORB keypointを対象にし、GSORBコアの変更や再ビルドを避ける。
- ROS 2の`sensor_msgs`は既に`gsorb_ros2`の依存に含まれており、PointCloud2のための追加message packageは不要。

## 3. 配信仕様

| 項目 | 初期仕様 |
|---|---|
| Topic | `/gsorb_stereo/feature_points` |
| Message | `sensor_msgs/msg/PointCloud2` |
| Frame | `map`（現在のOdometry/Pathと合わせる） |
| Header stamp | 入力左右画像のうち左画像のstamp |
| Fields | `x`, `y`, `z`（float32） |
| 点の座標 | 現フレームkeypointのStereo深度を逆投影し、`Tcw`の逆行列でmap座標へ変換 |
| 発行頻度 | Stereo callbackごと。tracking stateが`OK`の場合に発行 |
| QoS | RViz向けのSensorData QoSを基本とする |
| 空点群 | tracking失敗、無効pose、または深度付きkeypointがない場合に空cloudを発行し、古い表示を残さない |

色やintensityは初期版では付けず、RViz2のFlat Colorで表示する。点群の表示色、サイズ、表示範囲はRViz設定で調整する。

## 4. 実装手順

### 4.1 NodeにPublisherを追加

1. `gsorb_stereo_node.cpp`に`sensor_msgs/msg/point_cloud2.hpp`とPointCloud2 iterator headerを追加する。
2. `sensor_msgs::msg::PointCloud2`のPublisherを`~/feature_points`として作成する。絶対topic名は`/gsorb_stereo/feature_points`。
3. 追加のROS package依存は不要。CMakeLists/package.xmlは既存の`sensor_msgs`依存を再利用する。

### 4.2 KeypointとStereo深度からPointCloud2生成

`TrackRGBD()`呼び出し後、同じStereo callback内で`slam_->GetTrackedKeyPointsUn()`を取得し、SGBM深度とposeで3D化する。

1. メッセージの`header.frame_id`を`map`、stampを入力画像のstampにする。
2. PointCloud2をXYZの3つの`FLOAT32` fieldで構成する。
3. `tracking_state == OK`のとき、keypoint座標に対応する縮小済み深度を参照する。
4. 深度が0/非有限値、またはkeypointが画像範囲外なら除外する。
5. rectified intrinsicsを縮小率に合わせて変換し、keypointをカメラ座標へ逆投影する。
6. `Tcw`を反転してmap座標へ変換し、NaN/Infの点を除外してPointCloud2へ追加する。
7. tracking失敗時にも空点群を発行し、RVizに前フレームの点群が残らないようにする。

### 4.3 スレッド安全性の確認

`GetTrackedKeyPointsUn()`は状態mutex内でkeypoint vectorを値コピーして返すため、MapPointのraw pointerをROS callbackで参照しない。`GetTrackedMapPoints()`は一見利用可能だが、Tracking実装でtemporary MapPointを削除するため、現在の方式では使用しない。

- `TrackRGBD()`が返した後に取得するkeypoint vectorは値型なので、MapPointの寿命管理に依存しない。
- 深度画像とkeypointは同じprocessing resolutionであることを確認する。
- `Tcw`とOdometryのpose変換が同じmap座標規約であることを確認する。

### 4.4 RViz2設定

`config/gsorb_stereo.rviz`へ`rviz_default_plugins/PointCloud2` displayを追加する。

- Topic: `/gsorb_stereo/feature_points`
- Fixed Frame: `map`
- Style: Flat Squares
- Size: 0.01 m（RVizの表示状況に応じて調整）
- Color Transformer: FlatColor
- Decay Time: 0（最新フレームだけ表示）

RVizをlaunchと別プロセスで起動する既存運用でも同じ設定ファイルを使う。

### 4.5 ビルドと実行確認

実装後はROSラッパーだけを単一workerでビルドする。GSORB側の`build.sh`は実行しない。

```bash
cd /home/rg-asus-01/colcon_ws
colcon build --packages-select gsorb_ros2 --parallel-workers 1 --event-handlers console_direct+
```

#### Int-Ball2での起動コマンド

カメラtopicが配信中であることを確認してから、別ターミナルで次を実行する。Int-Ball2向けのVocabulary、設定YAML、左右topic、縮小率、RViz起動はlaunchの既定値に設定してあるため、引数なしで起動できる。PLY保存は`save_ply`で切り替える（既定値`true`）。

```bash
cd /home/rg-asus-01/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch gsorb_ros2 gsorb_stereo.launch.py
```

PLYを保存せずに起動する場合:

```bash
ros2 launch gsorb_ros2 gsorb_stereo.launch.py save_ply:=false
```

`save_ply:=false`ではGSORB設定を一時コピー上で上書きしてGaussian PLYの生成を無効にする。元の設定YAMLは変更しない。RVizだけを止めたい場合は`rviz:=false`を指定する。

起動後、別ターミナルでtopicを確認する。

```bash
source /opt/ros/humble/setup.bash
source /home/rg-asus-01/colcon_ws/install/setup.bash
ros2 topic info /gsorb_stereo/feature_points
ros2 topic echo --once /gsorb_stereo/feature_points
ros2 topic hz /gsorb_stereo/feature_points
```

RViz2ではPointCloud2 displayのstatusがOKになり、カメラ移動に伴って点群が更新されることを確認する。Fixed Frame、座標の単位（m）、画像topicとOdometryのstamp整合も確認する。

## 5. 完了条件

- `feature_points`がPointCloud2として発行され、`header.frame_id=map`である。
- 追跡中にXYZが有限値の点が得られ、追跡失敗時に古い点群が残らない。
- RViz2で点群が描画され、カメラ軌跡と同じmap座標系で移動する。
- 連続動作中にクラッシュ、過剰なCPU負荷、GPU負荷の有意な増加がない。
- 現フレームのORB keypointを深度で3D化したcloudであることを確認し、全地図の永続MapPoint cloudと区別する。

## 6. 将来の拡張

全MapPointを安定して発行するには、GSORBのMap APIへの安全なsnapshot accessor、map更新時の発行頻度制御、loop closure後の座標更新方針が必要になる。現在の公開`System` APIだけでは全MapPoint snapshotを取得できないため、現行実装の完了条件には含めない。

## 7. 実装状況

2026-11-06時点でPointCloud2 publisher、現在フレームのkeypointとStereo深度を使ったmap座標への変換、空点群発行、RViz2 displayを実装した。`colcon build --packages-select gsorb_ros2 --parallel-workers 1 --event-handlers console_direct+`は成功している。Int-Ball2のライブ画像でPointCloud2の`frame_id=map`、width 761（有効3D点761個）のメッセージを受信し、RViz2が`/gsorb_stereo/feature_points`を購読していることを確認した。確認時の短時間計測ではpoint cloud約0.8 Hz、入力画像約7.9 Hzであり、現在のGSORB処理全体はカメラ入力周期に追いついていない。これは追跡・mappingを含む処理全体のレートで、PointCloud2追加分の負荷とは切り分けていない。検証後にGSORB Stereoノードは正常終了し、RViz2は開いたまま（入力停止中）。

実装時に`GetTrackedMapPoints()`のraw pointerは使用しない方針に変更した。Tracking実装にフレーム内temporary MapPointを削除する経路があるため、ROS callbackからその寿命に依存しないよう、値コピーで取得できる`GetTrackedKeyPointsUn()`をStereo深度で3D化する。

RViz2設定は当初追加した表示ブロックで起動直後にsegfaultした。PointCloud2自体は有効（XYZ float32、point_step 12、row_stepとwidthが整合）だったため、ワークスペース内の既存RViz PointCloud2設定をベースに、特徴点・Path・Odometry・左rectified画像のtopicをGSORB Stereo向けに変更した。この設定ではRViz2が継続起動し、PointCloud2 subscriberを確認できた。

実データ実行の正常終了ではGaussian 138,220個を含むPLYを生成した。異なるファイルシステム間で`std::filesystem::rename`が失敗したため、今回のPLYは手動で`gsorb_ros2/config/GaussianModel.ply`へ移動した。Stereoノードのshutdown処理にはcopy/remove fallbackを追加し、単一workerのcolcon build成功を確認した。fallback実行自体の再現確認は未実施。
