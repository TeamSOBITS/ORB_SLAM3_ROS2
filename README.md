<a name="readme-top"></a>

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]

# ORB_SLAM3_ROS2

<!-- 目次 -->
<details>
  <summary>目次</summary>
  <ol>
    <li>
      <a href="#概要">概要</a>
    </li>
    <li>
      <a href="#セットアップ">セットアップ</a>
      <ul>
        <li><a href="#環境条件">環境条件</a></li>
        <li><a href="#インストール方法">インストール方法</a></li>
      </ul>
    </li>
    <li>
      <a href="#実行操作方法">実行・操作方法</a>
      <ul>
        <li><a href="#slamの起動方法">SLAMの起動方法</a></li>
        <li><a href="#出力トピック">出力トピック</a></li>
        <li><a href="#マップの保存方法">マップの保存方法</a></li>
        <li><a href="#保存したマップでの自己位置推定">保存したマップでの自己位置推定</a></li>
        <li><a href="#monoモード">monoモード</a></li>
        <li><a href="#imuの入力">IMUの入力</a></li>
        <li><a href="#stereo-inertialモードの初期化">stereo-inertialモードの初期化</a></li>
        <li><a href="#自己位置推定の精度計測方法">自己位置推定の精度計測方法</a></li>
        <li><a href="#ros2-runでの起動方法">ros2 runでの起動方法</a></li>
      </ul>
    </li>
    <li><a href="#計測結果">計測結果</a></li>
    <li><a href="#トラブルシューティング">トラブルシューティング</a></li>
    <li><a href="#謝辞">謝辞</a></li>
  </ol>
</details>

## 概要
ORB-SLAM3をROS 2で使うためのラッパーパッケージです．
Int-Ball2 simulatorのメインカメラ・ステレオカメラ・IMUを入力として，`mono`モード，`stereo`モード，`stereo-inertial`モードでVisual SLAMを行い，点群・カメラ画像・自己位置（odom）をRViz2で確認できます．

- launchファイル1つで`mono`，`rgbd`，`stereo`，`stereo-inertial`を切り替えて起動できます
- 点群・特徴点付きの画像・自己位置・軌跡をROS 2トピックとして出力し，RViz2で表示できます
- Int-Ball2のIMU（`ib2_msgs/IMU`）を`sensor_msgs/Imu`に変換して`stereo-inertial`モードに入力します
- 作成したマップをGUIから保存し，保存したマップを読み込んで自己位置推定（マップ固定）ができます
- シミュレータの真値と比較して，自己位置推定の精度を計測できます

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## セットアップ
ここで，本レポジトリのセットアップ方法について説明します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 環境条件
まず，以下の環境を整えてから，次のインストール方法に進んでください．
| System  | Version |
| --- | --- |
| Ubuntu | 22.04 (Jammy Jellyfish) |
| ROS    | Humble Hawksbill |
| Python | 3.10 |
| OpenCV | 4.5.4 |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### インストール方法

1. ORB-SLAM3本体（Humble対応版）をcloneしてビルドします．
   ```sh
   cd ~
   git clone -b humble-devel https://github.com/yuakaneda/ORB_SLAM3.git
   ```
   ```sh
   cd ORB_SLAM3
   ./build.sh
   ```
   ボキャブラリファイルは`~/ORB_SLAM3/Vocabulary/ORBvoc.txt`に展開されます．
2. Sophusをインストールします（`sophus/se3.hpp`が見つからない場合）．
   ```sh
   cd ~/ORB_SLAM3/Thirdparty/Sophus/build
   sudo make install
   ```
3. 依存パッケージをインストールします．
   ```sh
   sudo apt install ros-humble-vision-opencv ros-humble-message-filters
   ```
4. ROSの`src`フォルダに移動し，本レポジトリをcloneします．
   ```sh
   cd ~/colcon_ws/src/
   git clone https://github.com/yuakaneda/ORB_SLAM_ROS2.git ORB_SLAM3_ROS2
   ```
5. [CMakeLists.txt](CMakeLists.txt)の`ORB_SLAM3_ROOT_DIR`を，手順1でcloneしたORB-SLAM3のパスに書き換えます．
   ```cmake
   set(ORB_SLAM3_ROOT_DIR "/home/<user>/ORB_SLAM3")
   ```
6. パッケージをコンパイルします．
   ```sh
   cd ~/colcon_ws/
   colcon build --symlink-install --packages-select orbslam3
   source ~/colcon_ws/install/setup.bash
   ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## 実行・起動方法
`mode`を指定してlaunchを起動します．RViz2も同時に起動し，点群・画像・軌跡が表示されます．

単眼SLAM
```sh
ros2 launch orbslam3 orbslam3.launch.py mode:=mono
```
ステレオSLAM
```sh
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo
```
ステレオSLAM＋IMU
```sh
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial
```

#### 引数一覧

| 引数 | 説明 | デフォルト値 |
| --- | --- | --- |
| `mode` | SLAMのモード（`mono`，`rgbd`，`stereo`，`stereo-inertial`） | `stereo` |
| `vocabulary_file` | ORBボキャブラリファイルのパス | `~/ORB_SLAM3/Vocabulary/ORBvoc.txt` |
| `config_file` | 設定YAML（絶対パス，または[config](config)内のファイル名）．省略時は`mode`に応じて選択 | `mono`：[mono.yaml](config/mono.yaml)<br>`stereo`：[stereo.yaml](config/stereo.yaml)<br>`stereo-inertial`：[stereo_imu.yaml](config/stereo_imu.yaml) |
| `rectify` | ステレオ画像を平行化するか | `false` |
| `equalize` | 画像にCLAHEをかけるか（`stereo-inertial`のみ） | `false` |
| `use_sim_time` | シミュレーション時刻を使うか | `true` |
| `rviz` | RViz2を起動するか | `true` |
| `map_gui` | マップ保存ウィンドウを起動するか | `true` |
| `map_dir` | マップの保存先フォルダ（ウィンドウで変更可） | パッケージ直下の[map](map) |
| `map_name` | マップ名の初期値（ウィンドウで変更可）．空なら`map_日付_時刻` | 空 |
| `localization_only` | `config_file`で読み込んだマップを固定して自己位置推定のみ行うか（`stereo`，`stereo-inertial`のみ）．通常は[保存したマップでの自己位置推定](#保存したマップでの自己位置推定)のlaunchから使う | `false` |
| `left_topic` | 左カメラの画像トピック | `/camera_right/image_raw` |
| `right_topic` | 右カメラの画像トピック | `/camera_left/image_raw` |
| `imu_topic` | IMUトピック（`stereo-inertial`のみ） | `/imu/imu` |
| `imu_msg_type` | IMUの型（`sensor_msgs`，`ib2`）．`ib2`の場合は`ib2_msgs/IMU`を`sensor_msgs/Imu`に変換するノードも起動 | `ib2` |
| `camera_topic` | 画像トピック（`mono`のみ） | `/camera_main/image_raw` |
| `camera_info_topic` | カメラ情報トピック（`mono`のみ）．起動時に設定YAMLの内部パラメータと照合 | `/camera_main/camera_info` |
| `rgb_topic`，`depth_topic` | RGB・深度画像トピック（`rgbd`のみ） | `camera/rgb`，`camera/depth` |

> Int-Ball2では`cameraR_link`（`/camera_right`）が物理的に左側のカメラのため，左右のトピックを入れ替えて既定値にしています．

#### 使用例

```sh
# stereo-inertialモードをRViz2なしで起動
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial rviz:=false

# 設定ファイルを変更して起動（config内のファイル名を指定）
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo config_file:=stereo.yaml
```

終了するときはCtrl+Cを押します．終了時にキーフレームの軌跡が`KeyFrameTrajectory.txt`（起動したディレクトリ）に保存されます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 出力トピック

| トピック | 型 | 内容 |
| --- | --- | --- |
| `/orbslam3/map_points` | `sensor_msgs/PointCloud2` | アクティブマップの全MapPoint（点群） |
| `/orbslam3/current_frame` | `sensor_msgs/Image` | SLAMに入力した左画像．マップ点と対応がとれた特徴点を緑の点で表示 |
| `/orbslam3/odom` | `nav_msgs/Odometry` | 左カメラの自己位置．トラッキング中のみ出力 |
| `/orbslam3/path` | `nav_msgs/Path` | 自己位置の軌跡．マップがリセットされると消去 |
| `/orbslam3/imu` | `sensor_msgs/Imu` | `ib2_msgs/IMU`から変換したIMU（`imu_msg_type:=ib2`のとき） |

座標系`map`は，アクティブマップの最初の左カメラの光学座標系（x：右，y：下，z：前）です（`mono`モードでは入力カメラ）．`stereo-inertial`モードでもIMU初期化によって点群・軌跡が回転しないように補正しています．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### マップの保存方法
`orbslam3.launch.py`を起動すると，RViz2と一緒に「ORB-SLAM3 Map Saver」ウィンドウ（[map_saver_gui.py](scripts/map_saver_gui.py)）が開きます．
SLAMでマップを作成し，保存したいタイミングで**Save**を押すと，その時点のマップが保存されます．
```sh
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial
```

| 項目 | 説明 |
| --- | --- |
| Map folder | 保存先フォルダ．直接入力するか「Browse...」で選択する．既定はパッケージ直下の[map](map) |
| 保存済みマップの一覧 | Map folder内の保存済みマップ（`.osa`）を新しい順に表示する．クリックするとその名前がMap nameに入る |
| Map name | 保存するマップ名．既定は`map_日付_時刻`．「New name」で現在時刻の名前に戻す |
| Save | マップを保存する．同じ名前がある場合は上書きの確認が出る．保存中はトラッキングが一時停止する |

保存されるファイルは次の2つです．

| ファイル | 内容 |
| --- | --- |
| `<フォルダ>/<名前>.osa` | ORB-SLAM3のAtlas（キーフレーム・マップ点） |
| `<フォルダ>/<名前>.yaml` | 起動時の設定YAMLのコピー．`System.LoadAtlasFromFile`に保存したマップ（絶対パス）が書き込まれる |

GUIを使わずに，サービスで保存することもできます．
```sh
ros2 service call /orbslam3/save_map orbslam3/srv/SaveMap \
  "{map_dir: $HOME/colcon_ws/src/ORB_SLAM3_ROS2/map, map_name: test}"
```

#### 使用例

```sh
# 保存先とマップ名を指定して起動
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo map_dir:=$HOME/maps map_name:=iss_jpm

# マップ保存ウィンドウを出さずに起動
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo map_gui:=false
```

> マップは起動時の`mode`で作成されます（`mode`の既定値は`stereo`）．`stereo-inertial`で使うマップは`mode:=stereo-inertial`で作成してください．
> マップにキーフレームがまだ無い（SLAMのログに`New Map created`が出る前）場合は保存できません．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 保存したマップでの自己位置推定
[orbslam3_localization.launch.py](launch/orbslam3_localization.launch.py)で保存したマップを読み込み，マップを更新せずに（マップ固定で）カメラ画像を保存したマップと照合して自己位置を求めます．
```sh
ros2 launch orbslam3 orbslam3_localization.launch.py mode:=stereo map_file:=<マップ名>
```

#### 引数一覧

| 引数 | 説明 | デフォルト値 |
| --- | --- | --- |
| `mode` | `stereo`または`stereo-inertial`．マップを保存したときと同じモードを指定する（異なる場合は起動時にエラー） | `stereo` |
| `map_file` | マップ名（`map_dir`内），または`<名前>.yaml`／`<名前>.osa`のパス | なし（必須） |
| `map_dir` | `map_file`がマップ名のみのときに探すフォルダ | パッケージ直下の[map](map) |

その他の`orbslam3.launch.py`の引数（トピック，`rviz`，`use_sim_time`など）もそのまま指定できます．内部では`orbslam3.launch.py`を`config_file:=<名前>.yaml`，`localization_only:=true`，`map_gui:=false`で起動します．

起動後の動作は以下のとおりです．

- 起動直後は自己位置が不明な状態から始まり，マップ作成時に通った場所がカメラに映ると位置合わせ（リローカライズ）されます．SLAMのログに`Localization in loaded map ...`が出ればマップの読み込みは完了です
- 位置合わせされると`/orbslam3/odom`・`/orbslam3/path`が出力されます．座標系`map`はマップ作成時と同じです
- `/orbslam3/map_points`には読み込んだマップの点群が出力されます
- 見失っても新しいマップは作成せず，再び保存したマップと照合されるまで位置合わせを続けます
- 自己位置推定はカメラ画像のみで行います（ORB-SLAM3の自己位置推定モードがIMUに対応していないため，`stereo-inertial`でもIMUは使いません）
- マップは変更されず，終了時に上書き保存もされません

#### 使用例

```sh
# mapフォルダ内のマップ名を指定して起動
ros2 launch orbslam3 orbslam3_localization.launch.py mode:=stereo map_file:=map_20260930_183000

# stereo-inertialで作成したマップをyamlのパスで指定して起動
ros2 launch orbslam3 orbslam3_localization.launch.py mode:=stereo-inertial \
  map_file:=$HOME/colcon_ws/src/ORB_SLAM3_ROS2/map/<マップ名>.yaml
```

> `orbslam3.launch.py`と`orbslam3_localization.launch.py`は同時に起動しないでください．同じノード名・トピックを使うため，RViz2の点群や軌跡が交互に切り替わって表示されます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### IMUの入力
`stereo-inertial`モードは`sensor_msgs/Imu`しか受け取れません．Int-Ball2のIMU（`/imu/imu`）は`ib2_msgs/IMU`のため，`imu_msg_type:=ib2`（既定値）では変換ノード[ib2_imu_relay.py](scripts/ib2_imu_relay.py)を起動し，`/orbslam3/imu`に変換してSLAMに入力します．

| トピック | 型 | 内容 |
| --- | --- | --- |
| `/imu/imu` | `ib2_msgs/IMU` | シミュレータのIMU（約93Hz）．`stamp`，`acc_x..z`，`gyro_x..z`，`temperature` |
| `/orbslam3/imu` | `sensor_msgs/Imu` | `/imu/imu`を変換したIMU．SLAMの入力 |

変換ノードは以下のみを行い，値の座標変換・単位変換・フィルタは行いません．

- `header.stamp`に`stamp`をそのまま入れます
- `header.frame_id`を`imu_link`にします（`body`→`imu_link`は恒等変換のため，軸は機体座標系と同じ）
- 加速度・角速度をそのままコピーします
- 姿勢は含まれないため，`orientation_covariance[0]`を`-1`にします．`temperature`は捨てます

`imu_msg_type:=sensor_msgs`の場合は変換ノードを起動せず，`imu_topic`を直接SLAMに入力します．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### stereo-inertialモードの初期化
ORB-SLAM3はIMU初期化の完了（約10秒分の移動）までに機体がほぼ静止すると，マップをリセットします．
SLAMのログに`end VIBA 2`が出れば初期化は完了です．以後は静止してもリセットされません．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 自己位置推定の精度計測方法
SLAMの起動中に別の端末で実行すると，`/orbslam3/path`とシミュレータの真値（`/nav/true/navigation`）を比較し，位置誤差・姿勢誤差をCSVに記録します．5秒ごとにRMSEをログに出力します．
```sh
ros2 run orbslam3 odom_eval.py
```

#### パラメータ

| パラメータ | 説明 | デフォルト値 |
| --- | --- | --- |
| `csv_path` | 出力するCSVのパス | `~/orbslam3_odom_eval.csv` |
| `tbc` | 左カメラ→機体の変換行列（4×4，行優先） | [stereo_imu.yaml](config/stereo_imu.yaml)の`Tbc` |
| `max_time_diff` | 推定値と真値を対応づける時刻差の上限（秒） | `0.02` |
| `report_period` | ログ出力の周期（秒） | `5.0` |

#### 使用例

```sh
# 出力先を指定して計測
ros2 run orbslam3 odom_eval.py --ros-args -p csv_path:=$HOME/stereo_eval.csv
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### ros2 runでの起動方法
launchを使わずに各ノードを直接起動することもできます．
```sh
# 単眼
ros2 run orbslam3 mono PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE
```
```sh
# RGBD
ros2 run orbslam3 rgbd PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE
```
```sh
# ステレオ
ros2 run orbslam3 stereo PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE BOOL_RECTIFY
```
```sh
# ステレオ＋IMU
ros2 run orbslam3 stereo-inertial PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE BOOL_RECTIFY [BOOL_EQUALIZE]
```
```sh
# 保存したマップでの自己位置推定（ステレオ，ステレオ＋IMUのみ）
ros2 run orbslam3 stereo PATH_TO_VOCABULARY PATH_TO_MAP_YAML BOOL_RECTIFY --ros-args -p localization_only:=true
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## トラブルシューティング
Int-Ball2 simulatorで`stereo-inertial`モードを使う際の詳細（カメラ–IMU外部パラメータの求め方，微小重力への対応など）は[docs/stereo_inertial_ib2.md](docs/stereo_inertial_ib2.md)にまとめています．

| 症状 | 対処 |
| --- | --- |
| `sophus/se3.hpp`が見つからない | [インストール方法](#インストール方法)の手順2でSophusをインストールする |
| `not enough acceleration`が出続けてマップが作られない | 設定YAMLに`IMU.fastInit: 1`を追加する（[stereo_imu.yaml](config/stereo_imu.yaml)は設定済み） |
| `Not enough motion for initializing. Reseting...`でリセットを繰り返す | [stereo-inertialモードの初期化](#stereo-inertialモードの初期化)のとおり大きな並進を与える |
| `camera_info (...) does not match settings`が出る | `mono`モードで`camera_info`と設定YAMLの内部パラメータが異なる．[mono.yaml](config/mono.yaml)の`Camera.fx`などを`camera_info`の値に合わせる |
| RViz2で点群・軌跡が表示されない | Fixed Frameが`map`になっているか，SLAMのログに`New Map created`が出ているかを確認する |
| マップ保存時に`map not saved: the active map has no KeyFrames yet`が出る | マップの作成前に保存している．SLAMのログに`New Map created`が出てから保存する |
| `has no IMU.* settings: the map was saved in 'stereo' mode`が出る | `stereo`で作成したマップを`stereo-inertial`で開いている．`mode:=stereo`で起動するか，`mode:=stereo-inertial`でマップを作り直す（逆の場合も同様） |
| `localization_only: no map was loaded`が出て終了する | `config_file`に`System.LoadAtlasFromFile`が無い．[保存したマップでの自己位置推定](#保存したマップでの自己位置推定)のlaunchを使う |
| 自己位置推定で`/orbslam3/odom`が出ない | まだ位置合わせされていない．マップ作成時に通った場所をカメラに映す |
| RViz2の点群が点滅する | `orbslam3.launch.py`と`orbslam3_localization.launch.py`を同時に起動している．どちらか一方のみ起動する |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## 参考文献
[zang09/ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2) \
[UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/yuakaneda/ORB_SLAM_ROS2.svg?style=for-the-badge
[contributors-url]: https://github.com/yuakaneda/ORB_SLAM_ROS2/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/yuakaneda/ORB_SLAM_ROS2.svg?style=for-the-badge
[forks-url]: https://github.com/yuakaneda/ORB_SLAM_ROS2/network/members
[stars-shield]: https://img.shields.io/github/stars/yuakaneda/ORB_SLAM_ROS2.svg?style=for-the-badge
[stars-url]: https://github.com/yuakaneda/ORB_SLAM_ROS2/stargazers
[issues-shield]: https://img.shields.io/github/issues/yuakaneda/ORB_SLAM_ROS2.svg?style=for-the-badge
[issues-url]: https://github.com/yuakaneda/ORB_SLAM_ROS2/issues
