# GSORB-SLAM / ORB-SLAM3 の `/ib2/odom`・TF・RViz2 出力実装手順書

> 実装状態（2026-11-15）: ソース、launch、RViz2設定への実装と静的構文確認は完了。ビルドは利用者側で実施予定。起動テストは本作業の対象外。

## 1. 目的

`gsorb_ros2` または `ORB_SLAM3_ROS2` を Int-Ball2 シミュレータで起動したとき、SLAMが推定した機体姿勢を次の2経路へ出力し、RViz2で確認できるようにする。

| 出力 | 型 | 内容 |
| --- | --- | --- |
| `/ib2/odom` | `nav_msgs/msg/Odometry` | `iss_body` 座標系に初期整列した Int-Ball2 機体姿勢 |
| `/tf` | `tf2_msgs/msg/TFMessage` | `/ib2/odom` と同じ `iss_body -> ib2_slam` の動的Transform |

TFは任意の名前のトピックへ発行するものではない。`/ib2/odom` はOdometryトピックであり、TF broadcasterが送るTransformはROS 2の標準トピック `/tf` へ発行される。本書では「`/ib2/odom` と同じ姿勢をTFにも発行する」という仕様に統一する。

本書の対象は、現在ISS位置合わせが実装されている次の起動方法とする。

- `ros2 launch gsorb_ros2 gsorb_stereo.launch.py`
- `ros2 launch orbslam3 orbslam3.launch.py mode:=stereo`
- `ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial`
- `ros2 launch orbslam3 orbslam3.launch.py mode:=rgbd`

`mono` は現行launchで `slam_iss_alignment` を起動しないため対象外とする。

## 2. 前提と座標系

現行のSLAM出力は左カメラの姿勢である。

| SLAM | 入力姿勢 | map frame | camera frame |
| --- | --- | --- | --- |
| GSORB-SLAM | `/gsorb_stereo/path` | `gsorb_map` | `gsorb_camera`相当 |
| ORB-SLAM3 | `/orbslam3/path` | `orbslam3_map` | `orbslam3_camera`相当 |

一方、`/ib2/odom` ではカメラではなくInt-Ball2の `body` 姿勢を出す。既存の `slam_iss_alignment/scripts/slam_iss_alignment.py` は、Int-Ball2のカメラ取付変換 `Tbc` を使ってカメラ姿勢をbody姿勢へ変換し、最初の有効poseを同時刻の真値 `iss_body -> body` に合わせている。この処理を再利用する。

最終的なTF treeは次の形になる。

```text
iss_body
├── body                    # シミュレータ真値。既存TF
├── orbslam3_map            # ORB-SLAM3の初期整列済みmap。既存TF
├── gsorb_map               # GSORB-SLAMの初期整列済みmap。既存TF
└── ib2_slam                # 選択したSLAMによる推定body。今回追加する動的TF
```

`body` はシミュレータが真値TFのchildとして使用している。SLAM推定TFにも `body` を使うと、1つのchild frameに複数の親／発行元が存在するため使用しない。推定機体のchild frameは `ib2_slam` とする。

### 2.1 重要な制約

本手順の `iss_body` への初期整列は、シミュレータ真値TFを1回参照する。したがって `/ib2/odom` はSLAMのドリフト確認・可視化・評価用であり、真値を一切使わない実機向け自己位置出力ではない。最初のposeの残差は設計上0になる。

実機向けにする場合は、既知のdock初期姿勢や外部局所化で `iss_body -> <slam_map>` を決定し、真値参照を置き換える。

## 3. 実装方針

両SLAMノードへ同じTF処理を重複実装せず、両launchがすでに使用している共通ノード `slam_iss_alignment.py` に次を追加する。

1. 最新の整列済みbody poseを `nav_msgs/msg/Odometry` に変換する。
2. 同じheader、平行移動、回転を `TransformStamped` に変換する。
3. Odometryを設定されたトピックへ、Transformを `/tf` へ発行する。
4. launch引数で出力の有効／無効、トピック名、child frame名を変更できるようにする。
5. 両RViz設定のOdometry表示を `/ib2/odom` へ変更し、TF表示で `ib2_slam` を有効にする。

共通ノードを使うため、GSORB-SLAM本体の `gsorb_stereo_node.cpp`、ORB-SLAM3本体の `orbslam3-visualization.cpp`、両パッケージのCMake依存関係は変更しない。

## 4. `slam_iss_alignment.py` の変更

対象:

```text
colcon_ws/src/slam_iss_alignment/scripts/slam_iss_alignment.py
```

### 4.1 importを追加する

```python
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformBroadcaster
```

既存の `StaticTransformBroadcaster` は `iss_body -> <slam_map>` の初期整列TF用なので残す。今回の `iss_body -> ib2_slam` は時刻ごとに変化するため `TransformBroadcaster` を別に生成する。

### 4.2 パラメータとpublisherを追加する

`SlamIssAlignment.__init__()` に次を追加する。

```python
self.publish_ib2_odom_tf = self.declare_parameter(
    'publish_ib2_odom_tf', True).value
self.ib2_odom_topic = self.declare_parameter(
    'ib2_odom_topic', '/ib2/odom').value
self.ib2_child_frame = self.declare_parameter(
    'ib2_child_frame_id', 'ib2_slam').value

self.ib2_odom_pub = None
self.dynamic_tf_broadcaster = None
if self.publish_ib2_odom_tf:
    self.ib2_odom_pub = self.create_publisher(
        Odometry, self.ib2_odom_topic, 10)
    self.dynamic_tf_broadcaster = TransformBroadcaster(self)
```

起動時ログにも、出力の有効状態、トピック名、parent／child frameを表示する。

### 4.3 OdometryとTFを発行する関数を追加する

引数は整列後の4×4行列 `iss_body_pose` と入力画像由来のstampとする。

```python
def publish_ib2_pose(self, iss_body_pose, stamp):
    if not self.publish_ib2_odom_tf:
        return

    qx, qy, qz, qw = matrix_quaternion(iss_body_pose)

    odom = Odometry()
    odom.header.stamp = stamp
    odom.header.frame_id = self.world_frame
    odom.child_frame_id = self.ib2_child_frame
    odom.pose.pose.position.x = float(iss_body_pose[0, 3])
    odom.pose.pose.position.y = float(iss_body_pose[1, 3])
    odom.pose.pose.position.z = float(iss_body_pose[2, 3])
    odom.pose.pose.orientation.x = qx
    odom.pose.pose.orientation.y = qy
    odom.pose.pose.orientation.z = qz
    odom.pose.pose.orientation.w = qw
    self.ib2_odom_pub.publish(odom)

    transform = TransformStamped()
    transform.header = odom.header
    transform.child_frame_id = odom.child_frame_id
    transform.transform.translation.x = odom.pose.pose.position.x
    transform.transform.translation.y = odom.pose.pose.position.y
    transform.transform.translation.z = odom.pose.pose.position.z
    transform.transform.rotation = odom.pose.pose.orientation
    self.dynamic_tf_broadcaster.sendTransform(transform)
```

現行SLAMラッパーは速度を計算していないため、`odom.twist` は0のままとする。0を「静止」として制御に利用してはいけない。速度が必要な場合は、画像stamp間隔と連続poseから別途計算し、追跡リセット時に差分状態を破棄する。

### 4.4 `on_path()` から呼び出す

現行コードで次を計算した直後に呼ぶ。

```python
iss_body = self.alignment @ map_body
self.publish_ib2_pose(iss_body, pose.header.stamp)
```

ただし、`Path` メッセージには過去の全poseが含まれる。既存の `last_pose_stamp` 判定を通過した新規poseだけについて呼び出し、コールバックのたびに履歴全体のTFを再送しないこと。

推奨順序は次のとおり。

```python
for pose in msg.poses:
    stamp = stamp_seconds(pose.header.stamp)
    if self.last_pose_stamp is not None and stamp <= self.last_pose_stamp:
        continue
    # map_camera、map_body、iss_bodyを計算
    # aligned_body_pathへ追加
    self.publish_ib2_pose(iss_body, pose.header.stamp)
    self.last_pose_stamp = stamp
```

追跡中断中はSLAM Pathに新しいposeが追加されないため、OdometryとTFも発行されない。古い姿勢を現在値として再送しない。

## 5. launch引数の追加

### 5.1 GSORB-SLAM

対象:

```text
colcon_ws/src/gsorb_ros2/launch/gsorb_stereo.launch.py
```

次の引数を追加する。

```python
DeclareLaunchArgument('publish_ib2_odom_tf', default_value='true'),
DeclareLaunchArgument('ib2_odom_topic', default_value='/ib2/odom'),
DeclareLaunchArgument('ib2_child_frame_id', default_value='ib2_slam'),
```

`gsorb_iss_alignment` の `parameters` へ次を渡す。

```python
'publish_ib2_odom_tf': LaunchConfiguration('publish_ib2_odom_tf'),
'ib2_odom_topic': LaunchConfiguration('ib2_odom_topic'),
'ib2_child_frame_id': LaunchConfiguration('ib2_child_frame_id'),
```

### 5.2 ORB-SLAM3

対象:

```text
colcon_ws/src/ORB_SLAM3_ROS2/launch/orbslam3.launch.py
```

`generate_launch_description()` にGSORB-SLAMと同じ3引数を追加する。`launch_setup()` で値を取得し、`orbslam3_iss_alignment` の `parameters` へ渡す。

`publish_ib2_odom_tf` は既存の `resolve_bool_arg()` で検証したうえで、Pythonのboolとして渡す。

```python
'publish_ib2_odom_tf': publish_ib2_odom_tf == 'true',
```

出力は `iss_alignment:=true` のときだけ有効である。`iss_alignment:=false` の場合は共通ノード自体が起動しないため、`/ib2/odom` も今回のTFも出ない。

## 6. RViz2設定の変更

対象:

```text
colcon_ws/src/gsorb_ros2/config/gsorb_stereo.rviz
colcon_ws/src/ORB_SLAM3_ROS2/rviz/orbslam3.rviz
```

両ファイルで次を設定する。

1. `Global Options / Fixed Frame`: `iss_body` のままにする。
2. `rviz_default_plugins/Odometry` のTopicを `/ib2/odom` にする。
3. 表示名を `IB2SlamOdometry` にする。
4. `rviz_default_plugins/TF` を有効にする。
5. TF表示の `ib2_slam` を有効にする。

既存の `/orbslam3/odom` と `/gsorb_stereo/odom` はrawカメラ姿勢のデバッグに使えるためpublisherを削除しない。必要ならRVizに無効状態のOdometry displayとして残す。

Int-Ball2の3Dモデルを推定poseへ直接追従させるには、既存URDFのroot frameと `ib2_slam` を接続した推定表示専用RobotModelが別途必要になる。本手順の必須範囲はOdometryの軸表示とTF表示までとし、真値側 `body` のRobotModelとframeを共有しない。

## 7. ビルド

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
colcon build \
  --symlink-install \
  --packages-select slam_iss_alignment gsorb_ros2 orbslam3 \
  --parallel-workers 1 \
  --event-handlers console_direct+
source install/setup.bash
```

Pythonスクリプトとlaunch／RViz設定だけの変更だが、install spaceへ確実に反映するため対象パッケージを再ビルドする。

## 8. 単独起動と確認

シミュレータ、`/clock`、カメラ、`iss_body -> body` TFが起動済みであることを前提とする。各SLAMは同時ではなく、まず単独で確認する。

### 8.1 GSORB-SLAM

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 launch gsorb_ros2 gsorb_stereo.launch.py \
  rviz:=true \
  iss_alignment:=true \
  publish_ib2_odom_tf:=true \
  ib2_odom_topic:=/ib2/odom \
  ib2_child_frame_id:=ib2_slam
```

記録bagで左右画像のstamp差が現行 `sync_slop:=0.02` を超える場合だけ、bagの実測値に基づいて `sync_slop` を調整する。単に出力を得るために無条件で許容差を広げない。

### 8.2 ORB-SLAM3 stereo

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo \
  rviz:=true \
  map_gui:=false \
  iss_alignment:=true \
  publish_ib2_odom_tf:=true \
  ib2_odom_topic:=/ib2/odom \
  ib2_child_frame_id:=ib2_slam
```

`stereo-inertial` を使う場合は `mode:=stereo-inertial` に変更する。ISSの微小重力環境ではORB-SLAM3のIMU初期化条件に注意する。

### 8.3 トピック確認

```bash
ros2 topic info /ib2/odom --verbose
ros2 topic hz /ib2/odom
ros2 topic echo /ib2/odom --once
```

期待値:

```yaml
header:
  frame_id: iss_body
child_frame_id: ib2_slam
```

位置、姿勢、stampは新しいSLAM poseごとに更新されること。publisher countは単独起動時に1であること。

### 8.4 TF確認

```bash
ros2 run tf2_ros tf2_echo iss_body ib2_slam
ros2 topic hz /tf
ros2 run tf2_tools view_frames
```

`tf2_echo` の平行移動と回転が、同じstamp付近の `/ib2/odom.pose.pose` と一致することを確認する。`view_frames` では `ib2_slam` の親が `iss_body` であり、複数の親を持たないことを確認する。

### 8.5 RViz2確認

1. Fixed Frameが `iss_body` であることを確認する。
2. `IB2SlamOdometry` のStatusが `OK` であることを確認する。
3. Int-Ball2移動時にOdometryの座標軸が追従することを確認する。
4. TF displayで `iss_body -> ib2_slam` が更新されることを確認する。
5. tracking lost中に新規poseが発行されず、復帰後に更新が再開することを確認する。

## 9. 両SLAMを同時起動する場合

両方を既定値のまま起動すると、2ノードが同じ `/ib2/odom` と `ib2_slam` を発行する。Odometryには2 publisherが存在し、TFでは同じchild frameを2発行元が更新するため禁止する。

比較目的で同時起動する場合は名前を分ける。

GSORB-SLAM:

```bash
ros2 launch gsorb_ros2 gsorb_stereo.launch.py \
  rviz:=false \
  ib2_odom_topic:=/gsorb/ib2/odom \
  ib2_child_frame_id:=gsorb_ib2_slam
```

ORB-SLAM3:

```bash
ros2 launch orbslam3 orbslam3.launch.py \
  mode:=stereo \
  rviz:=false \
  map_gui:=false \
  ib2_odom_topic:=/orbslam3/ib2/odom \
  ib2_child_frame_id:=orbslam3_ib2_slam
```

比較用RVizを別に1つ起動し、2つのOdometry displayをそれぞれのトピックへ設定する。正式な `/ib2/odom` が1つ必要なシステムでは、評価で採用する一方だけを `/ib2/odom` へremapし、他方は方式固有名のままにする。

## 10. テスト項目

### 10.1 静的確認

- `python3 -m py_compile slam_iss_alignment.py` が成功する。
- `colcon build` が成功する。
- 各launchの `--show-args` に3つの追加引数が表示される。
- `publish_ib2_odom_tf:=false` で `/ib2/odom` publisherと `ib2_slam` TFが作られない。

### 10.2 動作確認

- GSORB-SLAM単独で `/ib2/odom` と `iss_body -> ib2_slam` が出る。
- ORB-SLAM3単独で同じインターフェースが出る。
- OdometryとTFのstamp、位置、姿勢が一致する。
- `/ib2/odom.header.frame_id == iss_body` である。
- `/ib2/odom.child_frame_id == ib2_slam` である。
- `/ib2/odom` のpublisher countが単独起動時に1である。
- RViz2のOdometryとTF displayが `OK` になる。
- SLAM map reset時に再整列され、古いセグメントの差分から不正なposeを作らない。
- 同時比較用の方式固有topic／frameではTF衝突がない。

## 11. トラブルシューティング

| 症状 | 確認内容 |
| --- | --- |
| `/ib2/odom` が存在しない | `iss_alignment:=true`、`publish_ib2_odom_tf:=true`、SLAM tracking、`/gsorb_stereo/path` または `/orbslam3/path` を確認する |
| Pathは出るが `/ib2/odom` が出ない | 画像stamp時刻の `iss_body -> body` TFがTF cache内にあるか確認する。bag再生では `use_sim_time:=true` と `/clock` を確認する |
| RVizでOdometryが表示されない | Fixed Frameが `iss_body`、Odometry topicが `/ib2/odom`、messageの `header.frame_id` が `iss_body` か確認する |
| TFが点滅・ジャンプする | `ros2 topic info /ib2/odom --verbose` と `view_frames` で二重publisherを確認し、方式ごとのtopic／child frameへ分離する |
| 真値の `body` が不安定になる | 推定TFのchildに誤って `body` を指定していないか確認し、`ib2_slam` に戻す |
| 姿勢軸が機体と90度ずれる | 左右カメラの選択、`Tbc`、光学座標系とlink座標系の変換を確認する。Odometryを単純remapしただけではcamera poseのままである |
| 最初の誤差が常に0 | 仕様どおり。最初の有効poseで真値へSE(3)初期整列している |

## 12. 完了条件

次をすべて満たした時点で完了とする。

1. GSORB-SLAMとORB-SLAM3を個別に起動したとき、共通インターフェース `/ib2/odom` が出る。
2. 同じ推定body poseが標準 `/tf` 上の `iss_body -> ib2_slam` として出る。
3. RViz2が `iss_body` 固定座標系でOdometryとTFをエラーなく表示する。
4. 真値 `body` frameと推定 `ib2_slam` frameが衝突しない。
5. 両SLAM同時比較時は、方式固有topic／frameへ分離できる。

