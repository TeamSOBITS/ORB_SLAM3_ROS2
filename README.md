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
Int-Ball2 simulatorのステレオカメラ・IMUを入力として，`stereo`モードと`stereo-inertial`モードでVisual SLAMを行い，点群・カメラ画像・自己位置（odom）をRViz2で確認できます．

- launchファイル1つで`mono`，`rgbd`，`stereo`，`stereo-inertial`を切り替えて起動できます（既定値はInt-Ball2 simulator向け）
- 点群・特徴点付きの画像・自己位置・軌跡をROS 2トピックとして出力し，RViz2で表示します（Pangolinのビューアは使いません）
- Int-Ball2のIMU（`ib2_msgs/IMU`）を`sensor_msgs/Imu`に変換して`stereo-inertial`モードに入力します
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

Int-Ball2 simulatorと組み合わせて使う場合は，[intball2_common](https://github.com/TeamSOBITS/intball2_common)（`ib2_msgs`，`move_relative`など）も必要です．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### インストール方法

1. ORB-SLAM3本体（Humble対応版）をcloneしてビルドします．
   本パッケージは本体の`System::GetAllMapPoints()`を使うため，こちらのforkを使ってください．
   ```sh
   cd ~
   git clone -b humble-devel https://github.com/yuakaneda/ORB_SLAM3.git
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

## 実行・操作方法
はじめにInt‑Ball2 simulatorを起動します．
次にROS2 Bridgeコンテナを起動します．

### SLAMの起動方法
`mode`を指定してlaunchを起動します．RViz2も同時に起動し，点群・画像・軌跡が表示されます．
```sh
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo
ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial
```

#### 引数一覧

| 引数 | 説明 | デフォルト値 |
| --- | --- | --- |
| `mode` | SLAMのモード（`mono`，`rgbd`，`stereo`，`stereo-inertial`） | `stereo` |
| `vocabulary_file` | ORBボキャブラリファイルのパス | `~/ORB_SLAM3/Vocabulary/ORBvoc.txt` |
| `config_file` | 設定YAML（絶対パス，または[config](config)内のファイル名）．省略時は`mode`に応じて選択 | `stereo`：[stereo.yaml](config/stereo.yaml)<br>`stereo-inertial`：[stereo_imu.yaml](config/stereo_imu.yaml) |
| `rectify` | ステレオ画像を平行化するか | `false` |
| `equalize` | 画像にCLAHEをかけるか（`stereo-inertial`のみ） | `false` |
| `use_sim_time` | シミュレーション時刻を使うか | `true` |
| `rviz` | RViz2を起動するか | `true` |
| `left_topic` | 左カメラの画像トピック | `/camera_right/image_raw` |
| `right_topic` | 右カメラの画像トピック | `/camera_left/image_raw` |
| `imu_topic` | IMUトピック（`stereo-inertial`のみ） | `/imu/imu` |
| `imu_msg_type` | IMUの型（`sensor_msgs`，`ib2`）．`ib2`の場合は`ib2_msgs/IMU`を`sensor_msgs/Imu`に変換するノードも起動 | `ib2` |
| `camera_topic` | 画像トピック（`mono`のみ） | `camera` |
| `rgb_topic`，`depth_topic` | RGB・深度画像トピック（`rgbd`のみ） | `camera/rgb`，`camera/depth` |

> [!NOTE]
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

座標系`map`は，アクティブマップの最初の左カメラの光学座標系（x：右，y：下，z：前）です．`stereo-inertial`モードでもIMU初期化によって点群・軌跡が回転しないように補正しています．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### stereo-inertialモードの初期化
ORB-SLAM3はIMU初期化の完了（約10秒分の移動）までに機体がほぼ静止すると，マップをリセットします．Int-Ball2は移動が遅いため，起動直後は大きな並進を続けて与えてください．
```sh
ros2 run intball2_programs move_relative -x 1.0
ros2 run intball2_programs move_relative -x -1.0
```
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
ros2 run orbslam3 mono PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE
ros2 run orbslam3 rgbd PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE
ros2 run orbslam3 stereo PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE BOOL_RECTIFY
ros2 run orbslam3 stereo-inertial PATH_TO_VOCABULARY PATH_TO_YAML_CONFIG_FILE BOOL_RECTIFY [BOOL_EQUALIZE]
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## 計測結果
Int-Ball2 simulator上で`move_relative`により同じ動作（総移動距離 約5 m，最大変位 約1 m）を与え，両モードの自己位置推定を真値と比較しました．

| 指標 | stereo | stereo-inertial |
| --- | --- | --- |
| 位置誤差 RMSE | 2.5 mm | 1.4 mm |
| 位置誤差 最大 | 7.1 mm | 7.3 mm |
| 姿勢誤差 平均 / 最大 | 0.06° / 0.28° | 0.04° / 0.13° |

計測条件・データ・再現手順は[results/2026-09-24_stereo_vs_stereo_inertial](results/2026-09-24_stereo_vs_stereo_inertial/README.md)を参照してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## トラブルシューティング
Int-Ball2 simulatorで`stereo-inertial`モードを使う際の詳細（カメラ–IMU外部パラメータの求め方，微小重力への対応など）は[docs/stereo_inertial_ib2.md](docs/stereo_inertial_ib2.md)にまとめています．

| 症状 | 対処 |
| --- | --- |
| `sophus/se3.hpp`が見つからない | [インストール方法](#インストール方法)の手順2でSophusをインストールする |
| `not enough acceleration`が出続けてマップが作られない | 設定YAMLに`IMU.fastInit: 1`を追加する（[stereo_imu.yaml](config/stereo_imu.yaml)は設定済み） |
| `Not enough motion for initializing. Reseting...`でリセットを繰り返す | [stereo-inertialモードの初期化](#stereo-inertialモードの初期化)のとおり大きな並進を与える |
| RViz2で点群・軌跡が表示されない | Fixed Frameが`map`になっているか，SLAMのログに`New Map created`が出ているかを確認する |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

## 謝辞
本レポジトリは[zang09/ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2)（[curryc/ros2_orbslam3](https://github.com/curryc/ros2_orbslam3)をもとに`stereo-inertial`モードを追加したもの）をもとに，ROS 2 Humble・Int-Ball2 simulator向けに改変したものです．
ORB-SLAM3は[UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)を使用しています．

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
