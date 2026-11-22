# ORB-SLAM3 / GSORB-SLAM のRViz Fixed FrameをISS基準へ合わせる手順書

## 1. 目的と結論

ORB-SLAM3とGSORB-SLAMのRViz2表示をInt-Ball2シミュレータのISSモデルに重ね、ISSを共通の基準として確認できるようにする。

**推奨Fixed Frameは`iss_body`**とする。シミュレータのInt-Ball2 body poseはTFの`iss_body <- body`で取得でき、既存ORB-SLAM3の誤差評価も真値を`iss_body`基準として扱っている。RVizでSLAM自己位置と真値を直接比較する目的なら、body真値のframeにFixed Frameを合わせるのが最も明確である。Int-Ball2がdock位置から開始することは初期pose/変換の算出に利用するが、それだけで`dock_body`を評価基準に選ぶ理由にはならない。

`dock_body`はドッキングステーションに原点・軸を合わせた局所座標系であり、dock近傍の移動やドッキング精度を主に評価する場合には適する。その場合は真値poseも`iss_body`から`dock_body`へ変換してから比較する必要がある。

URDFに存在する実際のフレーム名は`dock`ではなく`dock_body`である。`iss_body`から`dock_body`への固定jointがある。RViz Fixed FrameにはTFに実在する名前を指定する。

この変更はRVizの`Fixed Frame`文字列を書き換えるだけでは完了しない。現在SLAMがpublishする`map`は起動時に作られる任意原点であり、ISS座標系とのTFがない。`iss_body`と各SLAM mapの間に、初期カメラ姿勢を基にした正しい変換を用意して初めて、軌跡・点群がISSモデルに正しい位置と向きで重なる。

この手順書に基づく実装は完了した。以下の実装内容・起動方法・動作確認結果を記録する。

## 2. 現行構成の調査結果

| 項目 | ORB-SLAM3 | GSORB-SLAM |
|---|---|---|
| RViz設定 | `ORB_SLAM3_ROS2/rviz/orbslam3.rviz` | `gsorb_ros2/config/gsorb_stereo.rviz` |
| 現在のFixed Frame | `map` | `map` |
| Odometry / Path | `header.frame_id=map` | `header.frame_id=map` |
| 点群 | map基準でpublish | `/gsorb_stereo/feature_points`を`map`基準でpublish |
| SLAM map原点 | アクティブmapの起点に依存 | GSORB起動後のmap起点に依存 |

Int-Ball2のISS URDF (`intball2_programs/urdf/iss.urdf`)では`dock_body`は`iss_body`の固定子フレームとして定義されている。既存RViz設定ではISS URDF表示が`iss_body`を、PLY表示が`dock_body`をFixed Frameにしている。どちらのフレームを選んでも同じ剛体構造を表せるが、原点と軸方向は異なる。

シミュレータ真値TFは`iss_body <- body`として取得できる。`/nav/true/navigation`は既存の誤差評価器で使われるtopicだが、動作環境によってはPublisherがあってもメッセージが流れないため、本実装では時刻付きTFを真値sourceにする。

## 3. `iss_body`と`dock_body`の比較

| 観点 | `iss_body` | `dock_body` |
|---|---|---|
| 基準の意味 | ISS構造全体の基準 | ドッキングステーションの原点・軸基準 |
| シミュレータ真値 | `iss_body <- body` TFから機体poseを取得できる | `iss_body`の真値をTF変換して使う必要がある |
| ISSモデルとの重ね合わせ | 直接的。ISS URDF用RViz設定と一致 | ISSモデル全体がdockに対する固定変換を通して表示される |
| SLAM結果比較 | ISS全体に対する自己位置、既存誤差評価との整合 | dock局所の接近・ドッキング誤差 |
| 推奨用途 | SLAM map/真値/ISSモデルの標準比較基準 | dock局所の作業に限定した表示 |

今回の目的は「SLAM自己位置とsim真値のズレを比較する」ことなので、真値と同じ`iss_body`を採用する。既存の[`odom_eval.py`](../scripts/odom_eval.py)は`/nav/true/navigation`を`iss_body`基準として読み、SLAMのcamera poseをbody poseに変換し、各SLAM map segmentの最初のposeで真値へ位置合わせして誤差を記録する。今回の可視化ノードは同じ初期整列方式を使い、真値poseは`iss_body <- body` TFから画像時刻で取得する。

`dock_body`を選んでもTFを通せば同じ物理姿勢を表せるが、真値との比較前に座標変換が一つ増える。初期位置がdockにあるというだけでFixed Frameを`dock_body`へ変えると真値のframeとRVizのframeが異なり、誤差の解釈が複雑になる。dock基準の誤差が目的になった時だけ、真値と推定値の両方を`dock_body`へ変換する。別名`dock`を新設する必要はない。

## 4. 座標合わせの設計

### 4.1 SLAM mapとISSのTFを用意する

RVizが`iss_body`をFixed Frameとして使うには、TF tree上に各SLAM出力frameから`iss_body`までの連続した変換が必要になる。設計上はSLAM出力frameをパッケージ別に一意にし、次のように接続する。

```text
iss_body
├── orbslam3_map
│   └── orbslam3_camera
└── gsorb_map
    └── gsorb_camera
```

現状は両パッケージが`map`と`camera`という同じframe名を使うため、同じROS TF tree上に同時起動するとframe名が衝突する。RVizのFixed Frameだけを`iss_body`に変更しても解消しない。実装では少なくともmap frameを`orbslam3_map`と`gsorb_map`に分ける。Odometry、Path、PointCloud2のheader、RViz設定が同じ名前を使うよう揃える。child frame名もTFをpublishする場合はパッケージ別にする。

### 4.2 初期姿勢からmap原点を登録する

各SLAM mapは独立に初期化されるため、ORB-SLAM3とGSORB-SLAMで別々の初期変換を求める。各SLAMの初期フレームについて、同じ時刻のカメラ光学frame姿勢をInt-Ball2 TFから取得し、その時点のSLAM mapにおけるカメラ姿勢と対応づける。map原点が初期カメラ座標系と一致しない場合は、SLAMが返す初期poseを含めて変換を計算する。

`iss_body`をparent、パッケージ別mapをchildとする固定変換を発行する。変換値は初期カメラ姿勢から算出し、位置だけでなく回転も含める。TF変換の向き（parentからchildへのpose）を明示し、逆変換を誤ってpublishしないよう既知姿勢で検証する。

この方法はmapが作られた地点をISS座標へ登録する。以後のSLAM軌跡・点群はRVizがTFでISS基準へ変換して表示する。ステレオSLAMはmetric scaleを持つため、単眼SLAMにある任意scale問題は対象外。ただし推定誤差やドリフトは残る。

### 4.3 運用上の境界

- SLAM起動時に利用できるInt-Ball2カメラのTFが正しいことが前提。画像stampとTF時刻を合わせる。
- 初期登録後に同じSLAM mapを継続する間は同一のmap-to-ISS変換を使う。
- SLAM reset、新しいAtlas map、再初期化でmap原点が変わった場合は、新しい変換を登録する。古いmapのTFを新mapへ流用しない。
- シミュレータのISSモデル/TFとSLAMで同じROS domainおよび時刻系を使う。`use_sim_time`設定も統一する。
- SLAM poseと画像は現在TFをpublishする設計とは限らない。Odometryのframe headerだけを変えてISS基準の数値へ置き換える方法は避け、データframeと実際の座標変換を一貫させる。

## 5. 実装内容と起動手順

### 5.1 実装した内容

- 共通パッケージ`slam_iss_alignment`がSLAMの`nav_msgs/Path`と同時刻の`iss_body <- body`シミュレータTFを使い、SLAM mapを`iss_body`へ初期登録する。
- Stereoカメラposeは各ラッパーのcamera-to-body外部パラメータでbody poseへ変換してから真値と比較する。
- map frameはORB-SLAM3が`orbslam3_map`、GSORB-SLAMが`gsorb_map`。両方を同時起動しても名前が衝突しない。
- 各方式について`/<prefix>/aligned_body_path`（初期登録した推定body軌跡）と`/<prefix>/ground_truth_path`（同じ画像時刻のbody真値軌跡）を`iss_body` frameでpublishする。
- 両RViz configのFixed Frameを`iss_body`にし、ISS RobotModel、map/点群、推定軌跡、真値軌跡を表示する。
- SLAM Pathがresetされて短くなった場合、整列を初期化し直す。

### 5.2 起動方法

端末でワークスペースをsourceして、対象launchを起動する。RVizはデフォルトで起動する。GSORBは確認時にPLYを保存しないよう`save_ply:=false`を指定できる。

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# GSORB-SLAM + RViz
ros2 launch gsorb_ros2 gsorb_stereo.launch.py save_ply:=false

# ORB-SLAM3 + RViz（別端末で起動）
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo map_gui:=false
```

両方のlaunchで`iss_alignment:=false`を指定すると位置合わせhelperは起動しない。その場合、RViz Fixed Frameを`iss_body`にしたままではSLAMデータが表示されないため、位置合わせを有効にして起動する。

RVizでは`GroundTruthBodyPath`と`AlignedEstimatedBodyPath`を有効にして軌跡を比較する。`gsorb_stereo.rviz`では特徴点cloud、ORB-SLAM3 configではmap pointsも表示される。Fixed Frameは`iss_body`。

### 5.3 ビルド

ROSラッパーと共通alignment packageは次のようにビルドできる。

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select slam_iss_alignment orbslam3 gsorb_ros2 --parallel-workers 1
source install/setup.bash
```

`build.sh`は実行しない。GSORB/ORB-SLAM3本体の`build.sh`が必要になった場合は、その対象と理由を示してユーザーに依頼する。

### 5.4 実機能の確認結果と解釈

Int-Ball2シミュレータのStereo topicを入力に、GSORB-SLAMとORB-SLAM3の両方を起動し、各alignment helperとRVizが起動することを確認した。両方のhelperが初期map登録を完了し、`iss_body <- gsorb_map`および`iss_body <- orbslam3_map`のTFが生成された。確認時のdock開始位置付近ではGSORB map原点のtranslationが`[10.934, -3.646, 4.137] m`となり、body真値TFと一致した。`aligned_body_path`と`ground_truth_path`はともに`iss_body`でpublishされる。

この方式は最初の有効poseを真値へ合わせるため、初期時点の位置・姿勢残差は設計上0になる。RVizで見える軌跡差は主にその後のSLAM driftを示す。dockからの開始時にある初期絶対誤差を評価する方式ではない。初期絶対誤差も必要な場合は、既知のdock開始poseを使ってmapを登録し、最初のposeを真値へ合わせない評価を別途実装する。

動作確認後もRVizおよびSLAM launchは起動したままにしている。終了する場合は各launch端末で`Ctrl+C`を押す。

## 6. 設計時の確認事項（記録）

### Phase A: 現行TFと初期姿勢を記録

1. Int-Ball2、カメラ、ISSモデルを起動し、`/tf`と`/tf_static`が出ていることを確認する。
2. `iss_body`、`dock_body`、左右カメラlink/optical frame、body frameの実際の接続を確認する。
3. 起動時刻付近でカメラ姿勢を保存し、画像stampとTF lookup時刻が一致することを確認する。
4. URDFの`iss_body`から`dock_body`への固定変換、およびISSモデル表示を確認する。

確認コマンド例（実際のカメラframe名は実行時のTF treeに合わせる）:

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo iss_body cameraR_link
ros2 run tf2_ros tf2_echo iss_body dock_body
```

実行時の`camera_info.header.frame_id`がcamera linkと異なる場合は、その光学frame名も確認し、SLAMが実際に使う画像に対応したframeを指定する。

### Phase B: frame命名と登録変換を実装

1. ORB-SLAM3とGSORB-SLAMのmap/camera frame名をそれぞれ一意なパラメータにする。
2. Odometry、Path、PointCloud2の`header.frame_id`とchild frameをそのパラメータに統一する。
3. 初期SLAM poseと同時刻のカメラ-to-ISS TFからmap-to-ISS変換を計算する。
4. 各SLAM mapごとに`iss_body -> orbslam3_map`、`iss_body -> gsorb_map`のTFをpublishする。reset/再初期化時の更新条件を実装する。
5. TF parent/childの向きと姿勢変換を、静止カメラ・既知軸方向のケースで確認する。

### Phase C: RViz設定とlaunchを更新

1. ORB-SLAM3とGSORB-SLAMのRViz configで`Global Options / Fixed Frame`を`iss_body`にする。
2. TF displayに`iss_body`、`dock_body`、両SLAM map、カメラframeを表示し、診断できるようにする。
3. 各PointCloud2、Path、Odometry displayのtopic/headerが対応するパッケージ別map frameと一致することを確認する。
4. SLAM launchからInt-Ball2と同じ`use_sim_time`を設定し、TF準備後にRVizを起動する。
5. ISS URDF表示とORB-SLAM3/GSORB-SLAM表示を同一RVizで確認できる統合launchまたは既存launch連携を用意する。

### Phase D: 動作確認

1. カメラ静止時にmap originが初期カメラ位置へ正しく重なることを確認する。
2. カメラを移動し、軌跡と点群がISSモデル内の通路・モジュールに対して同じ方向とスケールで動くことを確認する。
3. ORB-SLAM3とGSORB-SLAMを個別に試し、それぞれ別のmap frameで同じISS座標へ登録されることを確認する。
4. 両方を同時に表示し、TF frame collision、Message Filter、Extrapolationエラーがないことを確認する。
5. `dock_body`へFixed Frameを一時変更し、ISS全体表示が固定変換を通して維持されることを補助確認する。
6. SLAM reset/relocalization後にmap registrationを更新する挙動を確認する。

位置誤差を数値で比較する場合は既存の`ORB_SLAM3_ROS2/scripts/odom_eval.py`を参考にする。このスクリプトは各map segmentの初期姿勢を真値へ合わせる相対評価なので、開始時の絶対位置誤差は0に初期化され、その後のドリフトを測る。初期位置の絶対誤差も評価したい場合は初期合わせを適用せず、dockでの既知の開始poseを含むISS-to-map登録誤差を別に記録する。どちらの評価かCSVや表示で明記する。

## 7. ビルド・実装上の制約

- 実装後の修正は、稼働中ノードの影響を確認してから行う。
- `ORB_SLAM3`、`GSORB-SLAM`に限らず、こちらの判断で`build.sh`を実行しない。必要な場合は対象と理由を提示し、ユーザーが実行する。
- ROSラッパーの変更時は対象パッケージに絞った`colcon build --packages-select ... --parallel-workers 1`を使う。実行前に必要な確認を行い、カメラやシミュレータを意図せず起動しない。
- build/testの成否は、TFを使った実データ座標登録の正しさとは別に報告する。

## 8. 実装完了条件

- RViz2のFixed Frameが`iss_body`で、ISSモデル、ORB-SLAM3、GSORB-SLAMの表示が同じISS基準に重なる。
- 2つのSLAM map frameが一意で、同時起動してもTF上で衝突しない。
- 初期カメラ姿勢から求めた位置・回転がTF経由で反映され、単にframe名だけを変更した状態ではない。
- Odometry、Path、PointCloud2が対応するmap frameを宣言し、RVizがTF変換できる。
- `dock_body`にも切り替え可能で、dock基準の座標表示が一貫する。
- reset/新map開始時にmap登録が再計算または明示的に再初期化される。
- `build.sh`を実行していない。
