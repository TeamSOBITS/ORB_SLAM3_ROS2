# ORB_SLAM3_ROS2

[日本語](README.md) | [English](README_en.md)

## 概要

ORB-SLAM3のROS 2 Humble用ラッパーです。launchファイルで手法と入力トピックを設定します。地図点群、追跡画像、自己位置、軌跡を出力します。

![RViz2での点群と軌跡の表示](<Screenshot from 2026-09-28 09-53-17.png>)

## 目次

- [パッケージ構成](#パッケージ構成)
- [動作環境](#動作環境)
- [インストール方法](#インストール方法)
- [起動方法](#起動方法)
- [入出力トピック](#入出力トピック)
- [地図の保存と自己位置推定](#地図の保存と自己位置推定)
- [Int-Ball2で使う場合](#int-ball2で使う場合)
- [トラブルシューティング](#トラブルシューティング)

### パッケージ構成

```text
ORB_SLAM3_ROS2/                 # リポジトリルート。ROS 2パッケージ名はorbslam3
├── launch/                     # 手法・入力トピックの設定と自己位置推定用launch
│   ├── orbslam3.launch.py
│   └── orbslam3_localization.launch.py
├── config/                     # カメラ・IMUの設定YAML
│   ├── mono.yaml
│   ├── stereo.yaml
│   ├── stereo_imu.yaml
│   └── ...                     # センサ・データセット別の設定
├── src/                        # mono、stereo、rgbd、stereo-inertialのノード実装
├── include/                    # 共通処理のヘッダ
├── scripts/                    # IMU変換、地図保存GUI、自己位置評価
├── srv/SaveMap.srv             # 地図保存サービスの定義
├── rviz/orbslam3.rviz          # RViz2の表示設定
├── map/                        # 保存した地図の置き場所
├── docs/                       # Int-Ball2向けの補足資料
├── CMakeModules/               # ビルド時の依存ライブラリ検出
├── install.sh                  # ROS 2側の依存パッケージを導入
├── CMakeLists.txt              # ビルド・インストール設定
└── package.xml                 # ROS 2パッケージ定義
```

## 動作環境

| 項目 | 対応環境 |
| --- | --- |
| Ubuntu | 22.04 (Jammy Jellyfish) |
| ROS    | Humble Hawksbill |
| ORB-SLAM3本体 | [TeamSOBITS/ORB_SLAM3](https://github.com/TeamSOBITS/ORB_SLAM3) の`main`ブランチ |

上記ORB-SLAM3本体に追加された2つのAPIが必要です。元のORB-SLAM3ではビルドできません。センサに合うキャリブレーションYAMLも用意してください。

## インストール方法

先に[ORB-SLAM3本体](https://github.com/TeamSOBITS/ORB_SLAM3#readme)をビルドします。共有ライブラリと`ORBvoc.txt`が必要です。

ROS 2 Humbleを読み込みます。

```bash
source /opt/ros/humble/setup.bash
```

ワークスペースの`src`へ移動します。

```bash
cd ~/colcon_ws/src
```

ラッパーを取得します。

```bash
git clone https://github.com/TeamSOBITS/ORB_SLAM3_ROS2.git ORB_SLAM3_ROS2
```

取得したディレクトリへ移動します。

```bash
cd ORB_SLAM3_ROS2
```

ROS 2側の依存を導入します。

```bash
bash install.sh
```

ワークスペースへ戻ります。

```bash
cd ~/colcon_ws
```

ラッパーをビルドします。

```bash
colcon build --symlink-install
```

ビルドしたパッケージを読み込みます。

```bash
source install/setup.bash
```

本体が`~/ORB_SLAM3`以外にある場合は、ビルド時に`-DORB_SLAM3_ROOT_DIR=<本体のパス>`を指定します。

Sophusのヘッダが見つからない場合は、本体のビルドディレクトリへ移動します。

```bash
cd ~/ORB_SLAM3/Thirdparty/Sophus/build
```

同梱のSophusをインストールします。

```bash
sudo make install
```

## 起動方法

先に[orbslam3.launch.py](launch/orbslam3.launch.py)の`mode`、各ファイルのパス、入力トピックを設定します。YAMLには実機のキャリブレーション値を入れます。

設定した手法でSLAMを起動します。

```bash
ros2 launch orbslam3 orbslam3.launch.py
```

| 手法 | `mode` | 概要 |
| --- | --- | --- |
| 単眼 | `mono` | 1台のカメラ画像でSLAMを行う |
| ステレオ | `stereo` | 左右2台のカメラ画像から奥行きを推定する |
| RGB-D | `rgbd` | カラー画像と深度画像を使う |
| ステレオ＋IMU | `stereo-inertial` | ステレオ画像とIMUを組み合わせる |

`config_file`には絶対パスか`config/`内のファイル名を設定します。既定のYAMLは次のとおりです。実際のセンサに合わせて変更してください。

| `mode` | 既定の`config_file` |
| --- | --- |
| `mono` | `config/mono.yaml` |
| `stereo` | `config/stereo.yaml` |
| `rgbd` | `config/rgb-d/RealSense_D435i.yaml` |
| `stereo-inertial` | `config/stereo_imu.yaml` |

| 主な引数 | 内容 | 既定値 |
| --- | --- | --- |
| `vocabulary_file` | ORBボキャブラリのパス | `~/ORB_SLAM3/Vocabulary/ORBvoc.txt` |
| `rectify` | ステレオ画像を平行化 | `false` |
| `equalize` | ステレオ＋IMU画像にCLAHEを適用 | `false` |
| `use_sim_time` | `/clock`を使用 | `false` |
| `rviz` | RViz2を起動 | `true` |
| `map_gui` | 地図保存GUIを起動 | `true` |
| `map_frame_id` | 地図の座標系名 | `map` |
| `imu_msg_type` | `sensor_msgs`または`ib2` | `sensor_msgs` |
| `iss_alignment` | Int-Ball2の真値との位置合わせノードを起動 | `false` |

画面が不要なら`rviz`と`map_gui`を`false`にします。`/clock`を使う場合は`use_sim_time`を`true`にします。

## 入出力トピック

画像入力は`sensor_msgs/msg/Image`、単眼のカメラ情報は`CameraInfo`、通常のIMU入力は`Imu`です。画像時刻とキャリブレーションを合わせてください。

| 出力トピック | 型 | 内容 |
| --- | --- | --- |
| `/orbslam3/map_points` | `sensor_msgs/msg/PointCloud2` | アクティブマップの点群 |
| `/orbslam3/current_frame` | `sensor_msgs/msg/Image` | 追跡に使用する画像 |
| `/orbslam3/odom` | `nav_msgs/msg/Odometry` | カメラの自己位置。追跡中に出力 |
| `/orbslam3/path` | `nav_msgs/msg/Path` | 自己位置の軌跡 |

## 地図の保存と自己位置推定

地図保存GUIの**Save**か`/orbslam3/save_map`で保存します。`map_dir`と`map_name`で保存先を指定します。地図の`.osa`と設定の`.yaml`ができます。

保存先を変更する場合は、`orbslam3.launch.py`の`map_dir`の既定値を編集します。

地図を使う自己位置推定は`stereo`と`stereo-inertial`に対応します。保存時と同じ手法を選び、`map_file`に地図名かファイルパスを設定します。

先に[自己位置推定用launch](launch/orbslam3_localization.launch.py)の`mode`、`map_dir`、`map_file`を設定します。入力トピックは`orbslam3.launch.py`で設定します。

保存した地図で自己位置推定を起動します。

```bash
ros2 launch orbslam3 orbslam3_localization.launch.py
```

## Int-Ball2で使う場合

同梱の設定と一部の既定トピックはInt-Ball2向けです。`cameraR_link`が物理的に左側なので、左右の入力は次の対応です。

| ステレオ入力 | トピック |
| --- | --- |
| 左 | `/camera_right/image_raw` |
| 右 | `/camera_left/image_raw` |

ステレオ＋IMUのlaunch設定は次のとおりです。IMU変換には`ib2_msgs`が必要です。

| 設定 | 値 |
| --- | --- |
| `mode` | `stereo-inertial` |
| `imu_topic` | `/imu/imu` |
| `imu_msg_type` | `ib2` |
| `use_sim_time` | `true` |

真値との位置合わせには`iss_alignment=true`と`slam_iss_alignment`が必要です。詳しくは[Int-Ball2の設定](docs/stereo_inertial_ib2.md)を参照してください。

## トラブルシューティング

| 症状 | 確認事項 |
| --- | --- |
| `ORB-SLAM3 library not found` | 本体をビルドし、`ORB_SLAM3_ROOT_DIR`を指定する |
| `vocabulary_file not found` | 本体の`Vocabulary/ORBvoc.txt`が展開されているか確認する |
| `config_file not found` | YAMLのパスとファイル名を確認する |
| `camera_info ... does not match settings` | 単眼YAMLと`CameraInfo`の内部パラメータを一致させる |
| 地図や軌跡が表示されない | 入力トピック、時刻、追跡状態、RViz2のFixed Frameを確認する |

## 出典

このパッケージは[zang09/ORB_SLAM3_ROS2](https://github.com/zang09/ORB_SLAM3_ROS2)を基にしています。SLAM本体は[UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)に由来します。
