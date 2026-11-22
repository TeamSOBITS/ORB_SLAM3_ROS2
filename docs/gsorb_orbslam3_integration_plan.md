# GSORB-SLAM と ORB-SLAM3 の統合検討・実装手順

## 結論

現在の構成を土台にして、GSORB-SLAM と ORB-SLAM3 を同一環境で利用することは可能です。ROS 2側では、既存のORB-SLAM3ラッパーパッケージを独立して保ち、新たにGSORB-SLAMラッパーパッケージを独立して作成する方針が適切です。ただし、2つのラッパーを作るだけでは、GSORBがORB-SLAM3の地図を使ってGaussian Splattingする処理にはなりません。

このPCにはRGB-Dカメラ等が接続・起動されていないため、当面の作業範囲をGSORB ROS 2ラッパーパッケージの作成と`colcon build`成功までにします。センサーを使った起動確認やRViz2での実データ描画は後続段階です。パッケージには後続でそれらを実装できる構成を用意しますが、今はカメラ接続やデータ再生を前提にしません。共通の画像・深度データをそれぞれへ入力する構成を想定し、ORB-SLAM3のPoseをGSORB側のGaussian地図生成に使うことは後続の追加改造とします。既存GSORBの`TrackRGBD`は画像と深度からGSORB自身が追跡・地図構築を行うAPIで、ORB-SLAM3のPoseや地図を引数として受け取るAPIではありません。

なお、**禁止事項として、この作業に限らず、対象パッケージを問わず`build.sh`をこちらの判断で実行しません。** ビルド負荷でPCがフリーズし、PCを強制終了しなければならなくなるためです。`build.sh`が必要になった場合は、対象と実行コマンドをユーザーへ提示し、ユーザー自身の判断・タイミングで実行してもらいます。こちらでは実行しません。

## 現状確認

| 項目 | 現在の状態 | 統合への影響 |
|---|---|---|
| ROS 2ワークスペース | `colcon_ws`。ORB-SLAM3ラッパーは`ORB_SLAM3_ROS2`、パッケージ名`orbslam3` | ROS 2ノード、launch、RViz設定の追加先として使える |
| ORB-SLAM3 | `~/ORB_SLAM3`に本体ライブラリとVocabularyがあり、`colcon_ws/src/ORB_SLAM3_ROS2`に独立したROS 2ラッパーがある。mono / RGB-D / stereo / stereo-inertialを提供 | 既存パッケージをORB-SLAM3ラッパーとして維持する |
| GSORB-SLAM | `~/GSORB/GSORB_SLAM`にソースと既存共有ライブラリがあり、`colcon_ws/src/gsorb_ros2`にROS 2ラッパー初期実装を追加済み | 既存ライブラリを参照するラッパーのcolcon buildは成功。既存ライブラリが現在のソース・環境と一致するか、ノード実行可能かは未確認 |
| GSORBのAPI | `System::TrackRGBD`、`TrackStereo`、`TrackMonocular`がある。`TrackRGBD`はGaussian処理経路を使うが、現行`Tracking::GrabImageStereo`は従来の`Track()`へ進む | ROS 2 RGB-Dラッパーは初期版を作成し、colcon build済み。Stereo API呼出だけではGaussian mapは生成されない。実装手順は[GSORB Stereo ROS 2手順書](gsorb_stereo_ros2_implementation_plan.md)を参照 |
| GSORBの実用入力 | READMEの主経路と実行スクリプトはRGB-D。IMU入力のAPI/モードは見当たらない | ORB-SLAM3 stereo-inertialとの入力条件が異なる。GSORB側へIMU機能を期待しない |
| GSORB依存関係 | README記載はCUDA 11.8、PyTorch/libtorch 2.1.2、OpenCV 4.9 + contrib、CUDA対応Gaussian rasterizer等。CMakeにはConda環境と`sm_86`が固定指定 | ORB-SLAM3ラッパーのOpenCV/Pangolinと同一プロセスにリンクするのは衝突リスクが高い。別プロセスを推奨 |
| Gaussian表示 | `RVizSplat`に`gsplat_msgs`とRViz2表示プラグインがある | GSORBのGaussian出力をそのまま購読できるかはメッセージ/変換が未整備。現時点でPLYまたはROS配信形式のアダプターが必要 |

## 推奨アーキテクチャ

```text
共通データ供給
   ├── ORB-SLAM3 ROS 2ノード（現行。stereo-inertial等）
   └── GSORB ROS 2ラッパーパッケージ（初期実装済み。まずRGB-D）
          ├── GSORB自身がRGB-DからPoseとGaussian mapを推定
          └── 結果をROS 2トピック/ファイルへ出力

結果の比較・表示（ROS 2）
```

GSORBとORB-SLAM3を単一プロセスへリンクせず、GSORBは独立実行ファイルまたは独立ワークスペース/コンテナからROS 2トピックを介して接続します。これによりOpenCV、Pangolin、libtorch、CUDAなどの依存競合を切り分けられます。まずは同一データを両方へ供給し、別々の名前空間（例：`/orbslam3/*`、`/gsorb/*`）で出力します。

想定している「ORB-SLAM3で取得したデータを基にGSORB-SLAMで処理する」は、入力データの意味を分けてください。RGB画像・深度・時刻を指すなら、ROS 2トピックをGSORBラッパーへ配信する設計で進められます。この場合、GSORBは受け取った画像・深度から独自にPoseを推定し、Gaussian地図を作ります。ORB-SLAM3の推定Poseを使ってGSORBのカメラ軌跡を固定・補正し、その軌跡に沿ってGaussianを最適化する意味なら、現行GSORB APIにその入力口が見当たらないため、GSORBのTracking/Mapping/Rasterization間のデータフローを改造する必要があります。ORB-SLAM3の疎なMapPointだけをGSORBへ渡してGaussian地図を作る処理でもありません。画像（できれば深度）と対応Pose、カメラ校正が必要です。

現在の機材入力が左右カメラとIMUだけの場合、ORB-SLAM3は現状のstereo-inertial構成を続けられます。GSORBは、Stereo APIはあるものの、現行Stereo処理はGaussian trackingを通りません。まずはステレオ画像から同期・校正済みのdense depthを作り、既存`TrackRGBD`のGaussian処理へ渡す方式が候補です。Stereo固有の手順は[GSORB Stereo ROS 2手順書](gsorb_stereo_ros2_implementation_plan.md)に記載します。

## 実装手順

### 0. 入力と統合目標を固定する

1. 対象データを決める（既存RGB-D rosbag/データセット、またはInt-Ball2のステレオ画像から生成する深度）。
2. 最初の成果を「並行実行・比較」とする。融合が必須なら、融合対象（姿勢、点群、Gaussian地図、ループ閉じ込み結果）と評価指標を先に決める。
3. タイムスタンプ、カメラ座標系、単位、初期姿勢、スケールの扱いを記録する。ORB-SLAM3とGSORBの座標系・スケールが一致すると仮定しない。

### 1. 現環境の再現性を記録する

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg list | grep -E '^(orbslam3|gsplat_)'
nvcc --version
nvidia-smi
pkg-config --modversion opencv4
```

加えて、GSORBの`build.sh`、Conda環境、libtorch、OpenCV、GPU compute capabilityを記録します。GSORBのCMakeにはCondaパスと`sm_86`が直接書かれているため、実機GPUと合わなければビルド設定を修正します。既存の共有ライブラリがあることだけで、クリーンビルド可能とは判断しません。

### 2. 本体ビルド（ユーザー実施のチェックポイント）

**禁止事項:** 対象パッケージを問わず、こちらの判断で`build.sh`を実行しません。ビルド負荷でPCがフリーズし、強制終了が必要になるためです。ビルドが必要になった時点で対象とコマンドを案内し、実行はユーザーのタイミングに委ねます。この段階に記載するのは手順上の順番と確認事項です。

1. ORB-SLAM3本体のビルドが必要と判断した場合、`~/ORB_SLAM3/build.sh`を実行するようユーザーへ案内する。
2. GSORB-SLAM本体のビルドが必要と判断した場合、依存環境を確認したうえで`~/GSORB/GSORB_SLAM/build.sh`を実行するようユーザーへ案内する。
3. その他のパッケージで`build.sh`が必要になった場合も同様に、対象とコマンドをユーザーへ案内する。
4. ユーザーから実行完了の連絡を受けた後、ログと生成物を確認する。既存の必要ライブラリがあれば、`build.sh`の実施前でもROS 2ラッパーの`colcon build`を進めてよい。

ORB-SLAM3本体には既にライブラリとVocabularyが見え、GSORBにも既存ビルド成果物が見えます。これらが現行ソース・環境と一致するかは別途確認が必要ですが、再ビルドが必要な場合も実行はユーザーに依頼します。

### 3. GSORB単体を既存RGB-Dデータで確認する

1. GSORB READMEの環境条件（CUDA 11.8、PyTorch/libtorch、OpenCV 4.9 + contrib、Gaussian rasterizer等）を満たす。
2. `GSORB/GSORB_SLAM/CMakeLists.txt`のConda環境パス、CUDAアーキテクチャ、依存パスを実機に合わせる。
3. ユーザーが上記チェックポイントで本体をビルドした後、READMEのRGB-Dデータセットで追跡・Gaussian生成・保存ができることを確認する。
4. 入力RGB、深度画像の型/単位、出力カメラ姿勢の座標規約、Gaussian保存形式を記録する。

この単体実行確認はセンサーまたはデータセットが使える後続段階で行います。ROS 2ラッパーのコンパイルは既存の共有ライブラリを参照して先行できますが、コンパイル成功だけではリンク先ライブラリで実際にRGB-D処理できることを保証しません。

### 4. 2つのROS 2ラッパーパッケージを独立させる

ORB-SLAM3側は既存の`colcon_ws/src/ORB_SLAM3_ROS2`（パッケージ名`orbslam3`）を使い続けます。GSORB側は`colcon_ws/src/gsorb_ros2`に独立パッケージを追加済みです。GSORBの巨大な依存を既存`orbslam3`パッケージへ混ぜない構成です。RGB-D入力C++ノード、launch、Pose/Path/状態/入力画像の出力を初期実装し、対象パッケージの`colcon build`を確認しました。Gaussian配信・RViz2設定などは後続段階です。

#### 後続段階で作るROS 2機能（現在はcolcon buildまで）

下記はセンサー入力を確認できる段階での機能目標です。現在の第一段階では、実カメラを接続せずパッケージを作成して`colcon build`を通すところまでとし、ノード起動・画像処理・RViz2描画の動作確認は行いません。後続ではORB-SLAM3ラッパーのROS 2での使い勝手とRViz2可視化に揃え、GSORBで実装可能な機能を用意します。ORB-SLAM3固有のIMU、Atlas保存/再読込など、GSORB本体が備えていない機能まで同一にする意味ではありません。

1. **起動**: `gsorb_ros2` launchからノードを起動し、入力トピック、GSORB設定YAML、Vocabulary、出力名空間、RViz2起動有無、Gaussian公開周期などを引数で指定する。
2. **入力**: `sensor_msgs/msg/Image`のRGB・登録済み深度を購読し、`message_filters`で同期する。`cv_bridge`変換時にエンコーディング、深度型、スケール、無効深度値を検証してGSORB設定へ合わせる。
3. **処理**: GSORB `System`を一度初期化し、各同期フレームに`TrackRGBD`を呼ぶ。時刻を正しく渡し、コールバック内で処理をブロックし過ぎないようキュー/QoS/処理周期を設計する。
4. **Poseと状態**: 推定Poseを`nav_msgs/msg/Odometry`と`nav_msgs/msg/Path`で公開し、追跡状態もROS 2から確認可能にする。失敗フレームを明示し、無効Poseを有効値として配信しない。frame_idとカメラ光学座標の規約を決める。
5. **画像可視化**: 入力画像、またはGSORBが出せる追跡/特徴表示画像を`sensor_msgs/msg/Image`として公開し、RViz2のImage displayで確認できるようにする。特徴表示を得るAPIがなければ、初期段階は入力RGBとPose表示を対象にする。
6. **Gaussian可視化**: GSORBが生成するGaussianを保存またはスナップショット取得する経路を調べ、`gsplat_msgs/msg/SplatArray`へ変換して公開する。`RVizSplat`のGsplatDisplayで描画し、更新周期・全件再送/差分更新・座標frame・大規模データ時の負荷を決める。変換が未完成の間は、GSORBの公式出力ファイルを保存してRVizSplatのFile表示で確認する。
7. **RViz2設定**: GSORB用`.rviz`設定を用意し、Gaussian、軌跡/カメラPose、入力画像を選択済みで起動できるようにする。launch引数でRViz2を無効化可能にする。
8. **終了と保存**: Ctrl+C/ROS shutdown時にGSORBの処理スレッドを安全に終了し、軌跡とGaussian mapを設定した出力先へ保存する。保存形式と保存タイミングを明記する。
9. **依存分離**: ROS 2ノードはGSORB依存と共に独立実行プロセスとし、ORB-SLAM3本体/ラッパーと同一プロセスでOpenCV・Pangolin・libtorchを混在させない。

ORB-SLAM3と完全に同じAPIや機能数を再現するのではなく、ROS 2の起動方法、センサー入力、Pose/状態の確認、RViz2での結果確認という利用体験を揃えます。まずRGB-Dモードを対象とし、ステレオ・IMUは別途GSORB本体側で対応状況を確認してから範囲を拡張します。

ROS 2 Humbleと現在のRVizSplatのビルド互換性は、既存READMEにHumble向け変更の記述があるものの、実パッケージを含めてビルド確認してください。RVizSplatの表示メッセージがGSORB出力と一致しなければ変換ノードを設けます。

### 5. 共通入力で並行実行する

1. rosbagまたはセンサーから同じ時刻・同じRGB-D画像を両ノードへ配信する。
2. ORB-SLAM3とGSORBのトピックを名前空間で分離する。
3. Poseは時刻、座標系、カメラ光学フレーム、単位、初期姿勢を揃えて記録する。
4. ORB-SLAM3の既存odom評価スクリプト等を使い、追跡失敗数、軌跡誤差、処理時間、再構成品質を比較する。
5. RViz2では軌跡と通常点群を確認し、Gaussian表示はGSORB出力を`gsplat_msgs`形式へ変換できた後に追加する。

### 6. 必要な場合のみORB-SLAM3 Poseを使ったGaussian生成へ拡張する

「ORB-SLAM3で得たPoseをGSORBへ渡し、そのPoseに沿ってGaussian mapを作る」ことが必須なら、まず並行稼働を完成させた後の追加開発にします。GSORBの`System` APIへ外部Poseを渡すインターフェースがないため、GSORB内部のTrackingが出すPoseを外から与えるPoseへ置き換える/拘束するAPI、ORB-SLAM3との時刻・座標系・尺度変換、loop closureによる軌跡修正の反映方法を設計して実装する必要があります。ORB-SLAM3のPoseでGSORBを動かす方式はGSORBの通常の自己追跡モードとは異なるため、実装可能性とアルゴリズム上の妥当性をコード調査・小規模検証で確認してから採用します。

## 現在の第一段階の完了条件

- [x] GSORB ROS 2ラッパーパッケージが`colcon build --packages-select gsorb_ros2 --parallel-workers 1`でビルドできる。
- [x] カメラ/rosbagを起動せず、ノード実行とRViz2での実データ描画確認は後続段階とした。
- [x] `build.sh`を実行せず、必要時にユーザーへ案内する運用を維持した。

今回のビルドは、PC上に既に存在するGSORB共有ライブラリ、OpenCV、libtorch、CUDA/Pangolin環境を参照しています。`build.sh`は実行していません。ビルド成功はコンパイルとリンクの確認であり、ノード起動・カメラ入力・GPU推論・RViz2描画は確認していません。現在のCMake既定パスはこのPCの配置に合わせているため、他PCへ移す場合は変更が必要です。

## センサー利用可能後の完了条件

- [ ] GSORB本体が利用可能な状態で、RGB-Dデータから再構成できる。
- [ ] ORB-SLAM3 ROS 2ラッパーを従来どおり起動できる。
- [ ] GSORB ROS 2ノードが同期RGB-Dを受信し、時刻付きPose/状態を出力する。
- [ ] RViz2でGSORBのPose/Pathと入力画像を確認できる。
- [ ] GSORBのGaussian mapを`gsplat_msgs`として配信し、RVizSplatのGsplatDisplayで描画できる（Topic経路未完成時は公式ファイルをRVizSplat File表示で確認する）。
- [ ] GSORB終了時に軌跡とGaussian mapを保存できる。
- [ ] 同一データを両系統で再生し、出力時刻と座標系を確認できる。
- [ ] 追跡率、軌跡精度、処理速度、GPUメモリ使用量を記録する。

## 現段階の判断

**カメラを起動せずにGSORB ROS 2ラッパーの`colcon build`が成功しました。** 実データ処理とRViz2描画はセンサーまたはrosbag等が使える段階で確認します。「ORB-SLAM3で取得したデータ」が画像・深度ならGSORBへ渡してGSORB自身がPose推定とGaussian map生成を行います。ORB-SLAM3のPose/地図を使う意味なら別途内部改造が必要です。`build.sh`はパッケージを問わずこちらから実行せず、必要時に対象とコマンドを案内します。
