# GSORB RGB-DをInt-Ball2 Stereo topicで動かす手順書

## 目的

Int-Ball2の左右カメラから生成された深度画像を、GSORB-SLAMのRGB-Dラッパーへ入力する。Int-Ball2専用YAMLとlaunchを追加し、既存Xtion用launchを残す。

## 調査結果

### GSORB RGB-Dラッパーが受け付ける入力

`gsorb_rgbd_node`は次の2つの`sensor_msgs/msg/Image`をApproximateTimeで同期して処理する。

| 用途 | message type | 受け付けるencoding | 要件 |
| --- | --- | --- | --- |
| RGB画像 | `sensor_msgs/msg/Image` | `rgb8`、`bgr8`、`mono8` | 深度画像と解像度が一致する |
| 深度画像 | `sensor_msgs/msg/Image` | `32FC1`、`16UC1`（ほかに`mono16`） | RGB画像と同じ画素位置に対応する深度 |

ノードは深度をPointCloud2としては購読しない。標準RGB-D launchではRGB画像と深度画像の幅・高さが一致する必要がある。Int-Ball2専用launchでは、aspect ratioが一致する場合に限りRGBを深度画像サイズへ縮小できる。深度の実距離への変換にはlaunch引数`depth_map_factor`を使い、GSORB側の`DepthMapFactor`も同じ値にする。

### Int-Ball2 topicとの対応

| topic | 型 | 用途・判定 |
| --- | --- | --- |
| `/camera_left/image_raw` | `sensor_msgs/msg/Image` | RGB入力候補。左カメラの画像を使う |
| `/camera_right/image_raw` | `sensor_msgs/msg/Image` | ステレオ深度生成用の右画像。RGB-Dラッパーへ直接渡さない |
| `/stereo/depth` | `sensor_msgs/msg/Image` | RGB-D深度入力として使用する |
| `/stereo/points2` | `sensor_msgs/msg/PointCloud2` | 点群表示などに使うtopic。RGB-D深度入力には使用できない |
| `/stereo/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度生成側カメラ情報。GSORB RGB-Dラッパーは直接購読しない |

`intball2_stereo`のStereoNode実装は、`depth_m`を`32FC1`の`Image`として`/stereo/depth`へ出力する。名前の`depth_m`と生成コードから、値の単位はmであり、GSORB側の設定は`DepthMapFactor: 1.0`、launch引数は`depth_map_factor:=1.0`とする。

ROS graphで`/stereo/depth`は`sensor_msgs/msg/Image`、`/stereo/points2`は`sensor_msgs/msg/PointCloud2`であることを確認した。実行中の左画像は`rgb8`の800×800、CameraInfoは`fx=fy=476.7030836014194`、`cx=cy=400.5`、歪み係数0だった。StereoNodeの`processing.downsample: 4`によりdepthは`32FC1`の200×200、m単位で配信される。処理診断でもStereo pairが成功していることを確認した。

## 推奨する接続

```text
/camera_left/image_raw  ─┐
                         ├─ GSORB RGB-D node
/stereo/depth           ─┘

/camera_left/image_raw + /camera_right/image_raw
             └─ intball2_stereo ─┬─ /stereo/depth (Image, 32FC1, meter)
                                 └─ /stereo/points2 (PointCloud2)
```

したがって、GSORB RGB-Dの`rgb_topic`には`/camera_left/image_raw`、`depth_topic`には`/stereo/depth`を指定する。`/camera_left/image_raw`と`/stereo/depth`のheader timestampが近く、画角・解像度・画素位置が対応していることが必要。

## 実装時の手順

### 1. topicの型と実データを確認する

Int-Ball2およびStereoNodeを起動した端末とは別の、同じROS環境・`ROS_DOMAIN_ID`の端末で確認する。

```bash
ros2 topic type /camera_left/image_raw
ros2 topic type /camera_right/image_raw
ros2 topic type /stereo/depth
ros2 topic type /stereo/points2

ros2 topic info -v /camera_left/image_raw
ros2 topic info -v /stereo/depth
ros2 topic info -v /stereo/points2

ros2 topic echo /camera_left/image_raw --once --field encoding
ros2 topic echo /camera_left/image_raw --once --field width
ros2 topic echo /camera_left/image_raw --once --field height
ros2 topic echo /stereo/depth --once --field encoding
ros2 topic echo /stereo/depth --once --field width
ros2 topic echo /stereo/depth --once --field height

ros2 topic hz /camera_left/image_raw
ros2 topic hz /stereo/depth
```

期待値は両方が`sensor_msgs/msg/Image`、RGB encodingが`rgb8`または`bgr8`、左画像が800×800、depthが`32FC1`の200×200、どちらも継続してメッセージを受信できること。専用launchではRGBをdepthサイズへ縮小する。深度の一部にNaNやInfが含まれる場合があるため、それ自体はStereoの無効画素として想定される。

次にCameraInfoと画像の対応を確認する。

```bash
ros2 topic echo /camera_left/camera_info --once
ros2 topic echo /stereo/camera_info --once
```

GSORB RGB-Dのfx/fy/cx/cyにはRGB画像に対応する左カメラのintrinsicsを使う。画像がrectified済みなら、配信構成に応じて`P`の左上3×3を優先する。現在確認できた`/camera_left/camera_info`ではKとPの有効intrinsicsは同値。

### 2. RGB-D用GSORB YAMLを用意する

専用ファイル`colcon_ws/src/gsorb_ros2/config/gsorb_intball2_rgbd.yaml`を追加済み。既存の`gsorb_intball2_stereo.yaml`はそのまま流用しない。これはStereoラッパー向けの設定であり、処理解像度を200×200へ縮小する前提を含むため。

RGB-D YAMLの基本値は次のとおり。実際の画像encoding・解像度・CameraInfoを手順1で確認してから確定する。

```yaml
Dataset:
  name: intball2_rgbd
  type: tum
  path: datasets/intball2_rgbd
Camera:
  width: 200
  height: 200
  fx: 119.17577090035485
  fy: 119.17577090035485
  cx: 99.75
  cy: 99.75
  fps: 25.0  # 実測したRGB画像周期に合わせる
Camera.k1: 0.0
Camera.k2: 0.0
Camera.p1: 0.0
Camera.p2: 0.0
Camera.k3: 0.0
Camera.fps: 25.0
Camera.RGB: 1  # rgb8なら1、bgr8なら0
DepthMapFactor: 1.0
```

上記以外のORB extractor、Viewer、Mapping、Tracking、Evalution設定は`gsorb_xtion_rgbd.yaml`など既存RGB-D設定から引き継ぐ。`Camera.RGB`は画像encodingと一致させる。Stereo depthがm単位の`32FC1`であることを再確認し、YAMLとlaunch引数の両方を`1.0`にする。

### 3. Int-Ball2専用launchを起動する

Xtion向け既存launchのデフォルト値は維持し、Int-Ball2専用の`gsorb_rgbd_intball2.launch.py`を追加した。専用launchはRGB/depth topic、YAML、intrinsicsをデフォルト設定している。

```bash
ros2 launch gsorb_ros2 gsorb_rgbd_intball2.launch.py
```

RViz2は既定で起動する。topic、YAML、保存先などはlaunch引数で上書きできる。専用launchは`resize_rgb_to_depth:=true`を既定にし、800×800のRGBを200×200のdepth画像へ縮小する。intrinsicsは縮小後の値を指定する。初回確認でmapが生成される前に終了する場合、空mapのPLY保存で例外になる可能性があるため、`save_ply:=false`を指定して停止する。この終了時例外は未修正。

### 4. 同期とtrackingを確認する

```bash
ros2 topic info -v /camera_left/image_raw
ros2 topic info -v /stereo/depth
ros2 topic echo /gsorb_rgbd/tracking_state
ros2 topic hz /gsorb_rgbd/feature_points
ros2 topic echo /gsorb_rgbd/odom
```

`gsorb_rgbd`が両入力へsubscribeしていること、両方の画像が継続して配信されていること、`tracking_state`が追跡成功状態へ変化することを確認する。画像と深度のstamp差が大きいとApproximateTime同期が成立せず、tracking stateや出力topicが更新されない。

## 実装・動作確認での観察

- シミュレーター再起動後にStereo launchを再起動すると、StereoNodeが処理ペアとdepthを出力した。
- RGB画像は800×800、生成depthは200×200のため、初回GSORB起動時に解像度不一致が発生した。
- RGB-D wrapperへ`resize_rgb_to_depth`を追加し、同じaspect ratioの入力RGBをdepthサイズへ縮小する。GSORB YAMLは200×200、縮小後intrinsics（fx/fy=119.1758、cx/cy=99.75）を使う。

## 注意点・未確定項目

- `/stereo/points2`をRGB-D depth topicに指定してはならない。型がPointCloud2のため、現行wrapperのImage subscriberとは接続できない。
- `/stereo/depth`を使う構成では、GSORBが追跡・Gaussian mapを独自に推定する。`/stereo/points2`の点群を直接Gaussian初期化へ使う設計ではない。
- `/camera_left/image_raw`がStereoNodeの設定上`already_rectified`として扱われている。GSORB YAMLのintrinsicsは実際にGSORBへ渡す画像に対応した値でなければならない。raw画像に歪みがある場合は、rectified image topicを使うか、歪み係数・intrinsicsの扱いを別途整理する。
- シミュレーター再起動や通信復帰後に画像同期が止まっている場合は、Stereo launchを再起動してからdepthの周期と診断状態を再確認する。
- StereoNodeがDepth生成を有効にした設定で起動している必要がある。`/stereo/depth`のpublisher数が0、または周期が出ない場合は先にStereo側の起動と設定を直す。
- `build.sh`は実行しない。launch・C++などの変更を実装する段階でビルドが必要になった場合は、既存のGSORB/ORB-SLAM3 `build.sh`を勝手に実行せず、ユーザー側に手順を提示する。

## 実装チェックリスト

- [ ] 実行中ROS graphで左右画像、`/stereo/depth`、`/stereo/points2`の型を再確認する。
- [x] `/stereo/depth`が`32FC1`、m単位、200×200で連続配信されることを確認する。
- [x] RGBをdepthサイズへ縮小する`resize_rgb_to_depth`をRGB-D wrapperへ追加する。
- [ ] RGBと深度のstamp差・サイズ・画角が対応することを確認する。
- [x] RGB-D専用`gsorb_intball2_rgbd.yaml`を作成し、画像サイズとintrinsicsを記録する。
- [x] 左RGB画像と`/stereo/depth`を既定にした専用launchを作成する。
- [ ] RViz2でPathと特徴点Cloudを確認し、tracking stateを確認する。
- [ ] Gaussian PLYを保存し、出力ファイルと互換PLYを確認する。
- [ ] 空mapでのShutdown保存例外を修正・再確認する。
