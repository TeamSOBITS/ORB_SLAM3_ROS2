# GSORB-SLAM Stereo ROS 2ラッパー実装手順

## 目的と現在の作業範囲

`gsorb_ros2`にStereo入力を追加し、左右カメラを使ってGSORBのGaussian mapを作成できる構成を目指します。現PCにはカメラが接続されていないため、まずは実装と`colcon build`までを対象にします。カメラ/rosbagの再生、追跡性能評価、RViz2での実データ表示は後続段階です。

`build.sh`は対象パッケージを問わずこちらの判断で実行しません。必要になった場合は対象とコマンドを提示し、ユーザーの実行を待ちます。

## ソース調査の結果

GSORB-SLAMのStereo対応は、APIがあることとGaussian Splattingまで動くことを分けて考える必要があります。

| 調査箇所 | 確認した内容 | 実装への影響 |
|---|---|---|
| `System.h` / `System.cc` | `System::STEREO`と`TrackStereo(left, right, timestamp)`を公開 | ROS 2から呼び出す入口自体はある |
| `Tracking::GrabImageStereo` | Stereo pairから`Frame`を作り、従来の`Track()`を呼ぶ | 現在のStereo経路はGaussian追跡経路を使わない |
| `Tracking::GrabImageRGBD` | RGB-D `Frame`を作成し、`TrackWithGaussian()`を呼ぶ | Gaussian map生成はRGB-D経路で有効になっている |
| `Frame` / `StereoInitialization` | StereoからはORB特徴点に対応する疎な深度`mvDepth`を持つ。一方Gaussian処理はRGB画像と画素ごとの深度画像`mImDepth`を使用する | `TrackStereo`を呼ぶだけでは、Gaussian初期化に必要な密な色・深度が揃わない |
| `Render::AddGaussianForFrame` | FrameのRGB・depth画像とPoseを使ってGaussianを追加する | StereoをGaussian対応するには、密な深度画像を用意する経路が要る |
| Stereo設定/サンプル | `Examples/Stereo/EuRoC.yaml`等に左右カメラ校正、rectification、`Camera.bf`がある。ROSサンプルはROS 1で、Stereo実行例のビルド設定も現状コメントアウトされている | 設定形式や前処理の参考にはなるが、ROS 2 + Gaussian Splattingの動作証拠ではない |
| Gaussian保存 | `Render::SavePlyAndPrintTime`から`GaussianModel.ply`を書き出す経路がある | PLY保存は候補。Stereoでその保存経路まで到達するにはGaussian追跡の対応が必要 |

したがって、**既存コードのままStereo ROS 2ノードから`TrackStereo`を呼ぶだけでは、Stereo由来のGaussian mapを得られません。**

## 推奨方式: Stereo画像から深度を作り、GSORB RGB-D/Gaussian経路を使う

第一段階では、GSORBのコア追跡処理を大きく変更せず、次の経路にします。

```text
同期した左右画像
  → 校正値で左右画像をrectify
  → dense stereo matchingでdisparityを計算
  → 深度画像 depth = (fx × baseline) / disparity
  → GSORB System::TrackRGBD(left_rectified, depth, timestamp)
  → GSORBの既存TrackWithGaussian経路でPose/Gaussianを生成
```

この方式はステレオカメラを使いますが、GSORB内部のセンサー種別は`RGBD`です。左右画像から計算した深度をRGB-D APIへ与え、既存のGaussian経路に接続します。最初に動作可能性を確かめる方法として推奨します。

### 1. Stereo用設定を用意する

`gsorb_ros2/config/`にGSORB本体設定YAMLとOpenCV校正YAMLを追加しました。GSORB本体はyaml-cpp形式、StereoノードはOpenCV FileStorage形式を読むため、二つのファイルに分けています。設定値はGSORBの`Examples/RGB-D/tum/TUM2.yaml`と起動中のInt-Ball2トピックを基にしています。

Int-Ball2では左右画像topicを入れ替えて指定します。`/tf_static`の`cameraR_link`から`cameraL_link`への相対並進が0.05 mで、baselineは0.05 m、`fx=476.7030836`、`Camera.bf=23.8351542`です。左右`camera_info`の`P[3]`は両方に同じ`-33.3692`が出ておりTFと整合しないため、baseline算出には使わず、`K/D/R`の校正値だけを採用しています。

- GSORB本体設定: `gsorb_ros2/config/gsorb_intball2_stereo.yaml`
- OpenCV校正: `gsorb_ros2/config/gsorb_intball2_stereo_calibration.yaml`
- `DepthMapFactor: 1.0`（Stereoノードから深度をメートルで渡す）
- 現在のInt-Ball2設定はGSORB入力を`processing_scale:=0.25`（800×800から200×200）に縮小し、`Camera.*`内部値も縮小後の画像に合わせている。校正YAMLとStereo matchingは元の800×800で処理する。
- 左topic: `/camera_right/image_raw`、右topic: `/camera_left/image_raw`

設定に含める項目:

- 左右の内部行列、歪み係数、rectification回転、投影行列、解像度
- rectified画像の焦点距離`fx`、`fy`と主点`cx`、`cy`
- baseline（メートル）と`Camera.bf = fx × baseline`（pixel·meter）
- RGB/BGRの色順、カメラFPS、GSORBが読むORB・Viewer・Gaussian設定
- 深度をメートルで渡す場合の`DepthMapFactor: 1.0`
- `Viewer.mode`（1: Pangolin、2: OpenGL/ImGui）。内蔵Viewerを使う場合に必要
- `Evalution.savePly: true`（ノード正常終了時にPLYを保存する場合）

ORB-SLAM3用YAMLをそのままGSORBに渡せるとは限りません。GSORBの`System`初期化は`Dataset`、`Evalution`、`Viewer`等の独自キーも読むため、GSORB設定として必要なキーを残して統合します。特に`LEFT.*`/`RIGHT.*`の校正値と、GSORBの単眼カメラ値（`Camera.*`）が同じrectified画像系を表していることを確認します。

### 2. Stereo ROS 2ノードを追加する

既存の`gsorb_ros2`パッケージへ`gsorb_stereo_node`を追加し、RGB-Dノードは維持します。ノードの主要パラメータは以下とします。

| パラメータ | 用途 |
|---|---|
| `left_topic` / `right_topic` | 左右の`sensor_msgs/msg/Image`入力 |
| `settings_file` / `calibration_file` / `vocabulary_file` | GSORB設定、OpenCV形式のステレオ校正、Vocabulary |
| `rectify` | YAML校正値でrectifyするか。既にrectifiedされたトピックなら無効にする |
| `sync_queue_size` / `sync_slop` | 左右画像の近似同期条件 |
| `min_disparity` / `num_disparities` / `block_size` | dense stereo matching設定。画像サイズとカメラに合わせる |
| `max_depth` / `min_depth` | 無効・遠距離の深度を除外する範囲 |

実装項目:

1. 左右画像を`message_filters`で同期する。header timestamp差を記録し、許容差を超える組を処理しない。
2. encoding（RGB8/BGR8/mono8等）、左右の寸法一致、データ長を検証する。
3. 必要ならYAMLの`LEFT.K/D/R/P`、`RIGHT.K/D/R/P`からOpenCV rectification mapを作り、左右へ同じ校正設定を毎フレーム適用する。
4. rectified画像からグレースケールを作り、`cv::StereoSGBM`等のdense matchingでdisparityを計算する。SGBMの固定小数点出力はpixel disparityへスケールしてから深度へ変換する。
5. 正の有効disparityだけ`depth_m = (fx * baseline) / disparity_px`へ変換する。低テクスチャ、遮蔽、左右不整合、範囲外の値は0または明示した無効値にする。
6. rectified左RGB画像と`CV_32FC1`の深度（メートル）を`System(..., RGBD, ...)`の`TrackRGBD`へ渡す。設定の`DepthMapFactor`は入力深度単位と一致させる。
7. 既存ノードと同様にPose、Path、tracking state、入力画像をROS 2で出力する。無効Poseを新しい推定としてpublishしない。
8. 左右画像、rectified左画像、必要ならdisparity/depth previewをデバッグトピックに出す。デバッグ画像は後でRViz2のImage displayから確認できる。
9. `use_gsorb_viewer:=true`を指定するとGSORB内蔵Viewerを起動する。Viewerは実行中のSLAM mapを描画する。PLYファイルを後から読み込む機能は現在のGSORB Viewerにはない。

`cv::StereoSGBM`の初期値を無条件に固定しないでください。disparity範囲とblock sizeは解像度、baseline、最小/最大距離に依存します。まず設定パラメータ化し、rosbagを使える段階で調整します。

### 3. 起動設定とビルドを用意する

1. RGB-D用launchを維持し、Stereo専用の`gsorb_stereo.launch.py`を追加する。左右topic、GSORB YAML、rectify、SGBM、深度範囲、`use_gsorb_viewer`をlaunch引数で指定できるようにする。
2. CMakeに`gsorb_stereo_node`実行ファイルを追加する。OpenCV calib3d/imgprocを用いる場合、GSORB側OpenCV 4.9とリンクする。
3. ROS package依存へ`sensor_msgs`、`message_filters`、`nav_msgs`等、追加分を明記する。
4. 次のように追加パッケージだけを単一workerでビルドする。

   ```bash
   cd ~/colcon_ws
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   colcon build --packages-select gsorb_ros2 --parallel-workers 1
   ```

このビルドで確認するのは依存解決、コンパイル、リンクまでです。Stereo同期・rectification・disparity・GSORB追跡が正しいことはデータ再生で別途確認します。GSORB本体を再ビルドする必要がある場合は、`build.sh`を実行せず、対象コマンドをユーザーへ案内します。

Int-Ball2で起動するコマンド:

```bash
cd /home/rg-asus-01/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch gsorb_ros2 gsorb_stereo.launch.py
```

Int-Ball2向けVocabulary、GSORB設定、校正YAML、左右topic、処理縮小率、RViz起動はlaunchの既定値に設定しています。PLY保存は`save_ply:=true`（既定）で有効、`save_ply:=false`で無効にできます。例: `ros2 launch gsorb_ros2 gsorb_stereo.launch.py save_ply:=false`。設定YAML本体は変更しません。

前回のフル解像度launchでは初回フレームから約474,000 Gaussianができ、GSORBコアの固定200反復による`Init World`が高負荷で完了しませんでした。このためInt-Ball2用GSORB設定を200×200相当にし、Wrapperに`processing_scale`を追加しました。RViz用launch設定は`rviz:=true`で起動し、Odometry、Path、rectified left、depthを表示します。初期化が完了するかはこの縮小設定で再確認します。

### 3.1 GSORB内蔵ViewerとPLY保存

- 起動中にGSORBのSLAM mapを表示するには`gsorb_stereo.launch.py`へ`use_gsorb_viewer:=true`を渡します。設定YAMLには`Viewer.mode: 1`（Pangolin）または`Viewer.mode: 2`（OpenGL/ImGui）が必要です。
- ノード終了時に`System::Shutdown()`がPLY保存処理を呼びます。launch引数`save_ply`で有効/無効を指定します。出力名は`GaussianModel.ply`です。
- GSORB本体は終了時に作業ディレクトリの`experiments/intball2_stereo/GaussianModel.ply`へ書き出します。Stereo ROS 2ノードはshutdown後にそれを`colcon_ws/src/gsorb_ros2/config/GaussianModel.ply`へ移動します。`ply_output_directory`パラメータで保存先フォルダを変更できます。Gaussianが未生成の場合はPLYは作られません。
- GSORB内蔵Viewerは実行中のSLAM mapを描画するViewerで、既存PLYを読み込む機能はありません。保存後のPLYを開くには、PLY読込対応Viewer（またはGSORB ViewerへのPLY loader追加）が別途必要です。

### 4. 起動後に追加検証する

1. camera_infoまたは実機キャリブレーションで左右のintrinsics/extrinsicsとbaselineを確認する。
2. 同期ずれ、左右逆転、歪み補正後の縦方向ずれを画像で確認する。
3. 既知距離の物体でdisparityから得る深度スケールを確認する。
4. GSORBのPose追跡状態、軌跡、PLY保存とGaussian品質を確認する。
5. 追跡率、深度有効画素率、処理時間、CUDAメモリを記録する。

### 5. RViz2描画

- Pose/Pathと左画像、rectified画像、depth previewは既存のROS標準メッセージでRViz2へ表示できます。
- GSORBの`GaussianModel.ply`はGSORB側で保存可能な設定を確認し、ファイル出力を先に成立させます。RVizSplat READMEのFile表示機能でPLYを表示できるか確認します。
- ROS TopicでGaussianを流すのは次段階です。Gaussian位置・回転・スケール・opacity・spherical harmonicsを`gsplat_msgs/msg/SplatArray`へ変換するAPIがGSORBにないため、GSORB内部Gaussianの安全なsnapshot取得とGPU tensorからCPUメッセージへの変換を追加する必要があります。
- `System::GetRender()`はあるものの、公開`Render` APIにGaussian snapshot取得があるか、スレッド安全に読めるかを確認してからpublisherを実装します。

## 別案: GSORBコアをネイティブStereo Gaussian対応にする

Stereoセンサー種別のまま`TrackStereo`を使う要件がある場合は、上記のStereo-to-depth経路とは別にGSORBコア改造が必要です。

1. `Tracking::GrabImageStereo`のGaussian用処理経路を設計する。現在の`Track()`経路はGaussian mappingを呼ばない。
2. Stereo Frameからdense depth imageを生成し、rectified left RGBと同じサイズ・座標系の`mImDepth`を用意する。疎な`mvDepth`だけでは`Render::AddGaussianForFrame`やGaussian初期化の画素サンプリングを満たさない。
3. StereoInitializationで参照する`mImRGB`、`mImDepth`、参照点サンプルが初期化されることを保証する。
4. `TrackWithGaussian`、keyframe生成、RendererがStereo設定でも一貫して動くよう状態遷移と保存処理を調整する。
5. `System::TrackStereo`からのPose/StateとGaussian出力を、RGB-D経路と同じ契約で確認する。
6. 既存Stereoの追跡品質を壊さないよう、少なくともKITTI/EuRoC等の記録済みStereoデータで初期化、追跡、Gaussian生成、保存を比較する。

これは既存`TrackStereo`ラッパーの追加だけで済む作業ではありません。初回のROS 2実装ではStereo-to-depth経路を推奨し、native Stereo方式は必要性が明確になった段階で別マイルストーンにします。

## 現在の段階と完了条件

RGB-DとStereoラッパーの`colcon build`は完了しています。Int-Ball2の800×800画像を`processing_scale:=0.25`で処理し、baseline 0.05 mでGSORBの追跡とROS出力を確認しました。初回Gaussian初期化では約29,069個を生成し、full-resolution時に比べて初期化負荷を抑えられました。`rviz:=true`でRViz2も起動し、Odometry、Path、rectified left、depth previewの各topicを購読しています。

- [x] Stereo-to-depth方式のStereo ROS 2ノードと専用launchを追加する。launchから`use_gsorb_viewer`を指定できる。
- [x] calibration YAML読込、Stereo同期、rectification、SGBM disparity、depth変換コードを実装する。
- [x] `colcon build --packages-select gsorb_ros2 --parallel-workers 1`が成功する。
- [x] Int-Ball2の画像・camera_info topicを確認し、TFからbaseline 0.05 mを確認する。
- [x] GSORB設定と校正設定を作成し、yaml-cpp/OpenCV parserでそれぞれ読めることを確認する。
- [x] 初回Gaussian初期化が完了し、tracking_state（値2 = `OK`）とOdometryのメッセージを確認する。
- [x] RViz2を同時起動し、Odometry、Path、rectified left、depth previewの各topicにPublisherとRViz subscriberがあることを確認する。
- [x] 正常終了時に`GaussianModel.ply`が保存されることを確認する（2026-11-06、60,699 Gaussian、約3.3 MB）。
- [x] こちらの判断でいずれの`build.sh`も実行しない。

追跡状態（値2 = `OK`）とOdometryの実メッセージ、RViz subscriber接続、正常終了時のPLY保存まで確認済みです。2026-11-06に保存済みPLYを`colcon_ws/src/gsorb_ros2/config/GaussianModel.ply`へ移動し、Stereoノード終了時に同じ場所へ保存する処理を追加しました。変更後の`colcon build --packages-select gsorb_ros2 --parallel-workers 1`は成功しています。launch内のRViz起動が一度終了コード`-11`で落ちたため、RViz2は同じ設定ファイルを指定して単独起動し、GSORBの画像2 topic、Odometry、Pathへの購読を確認しました。

## 7. RViz2への特徴点PointCloud2表示

現在フレームのGSORB ORB keypointをStereo深度で3D化し、PointCloud2として表示する[実装手順書](gsorb_feature_pointcloud2_rviz_implementation_plan.md)に沿って実装し、Int-Ball2のライブ画像からPointCloud2データとRViz subscriberを確認しました。全期間のMapPoint地図ではなく、深度が有効な直近フレームのkeypointを対象とします。短時間の出力レート計測では約0.8 Hzとなり、入力画像約7.9 Hzに追いついていないため、リアルタイム動作は未達です。
