# ORB_SLAM3_ROS2

[日本語](README.md) | [English](README_en.md)

## 概要

ORB-SLAM3をROS 2 Humbleから使うためのラッパーパッケージです。単眼、ステレオ、RGB-D、ステレオ＋IMUを一つのlaunchファイルで選択し、入力トピックを起動時に指定できます。地図点群、追跡画像、自己位置、軌跡をROS 2に出力します。

## 目次

- [パッケージ構成](#パッケージ構成)
- [動作環境](#動作環境)
- [セットアップ](#セットアップ)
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

本パッケージは上記ORB-SLAM3本体に追加された`System::GetAllMapPoints()`と`System::SaveMap()`を使います。元のORB-SLAM3だけではビルドできません。カメラの内部パラメータ、歪み、ステレオ基線、IMU設定は、使用するセンサに合ったYAMLを指定してください。

## インストール方法

先に[ORB-SLAM3本体のREADME](https://github.com/TeamSOBITS/ORB_SLAM3#readme)に従って本体をビルドし、`lib/libORB_SLAM3.so`と`Vocabulary/ORBvoc.txt`があることを確認してください。

ROS 2 Humbleを読み込み、ラッパーを取得します。

ROS2 ワークスペースの `src` フォルダに移動します．
```bash
cd ~/colcon_ws/src
```
本レポジトリをクローンします．
```bash
git clone https://github.com/TeamSOBITS/ORB_SLAM_ROS2.git ORB_SLAM3_ROS2
```
レポジトリの中へ移動します．
```bash
cd ORB_SLAM3_ROS2
```
依存パッケージをインストールします．
```bash
bash install.sh
```
パッケージをビルドします．
```bash
cd ~/colcon_ws
colcon build --symlink-install
```
```bash
source install/setup.bash
```

ORB-SLAM3本体が`~/ORB_SLAM3`にある場合、`--cmake-args`は省略できます。別の場所に置いた場合は、`ORB_SLAM3_ROOT_DIR`にそのパスを指定してください。

ビルド時に`sophus/se3.hpp`が見つからない場合は、本体に同梱されたSophusをインストールしてから再度ビルドします。

```bash
cd ~/ORB_SLAM3/Thirdparty/Sophus/build
sudo make install
```

## 起動方法

起動前に[orbslam3.launch.py](launch/orbslam3.launch.py)内の`mode`、`vocabulary_file`、`config_file`、使用する入力トピックの既定値を環境に合わせて書き換えます。センサ用YAMLには実際のカメラ・IMUのキャリブレーション値を設定してください。

```bash
ros2 launch orbslam3 orbslam3.launch.py
```

| 手法 | `mode` | 概要 |
| --- | --- | --- |
| 単眼 | `mono` | 1台のカメラ画像でSLAMを行う |
| ステレオ | `stereo` | 左右2台のカメラ画像から奥行きを推定する |
| RGB-D | `rgbd` | カラー画像と深度画像を使う |
| ステレオ＋IMU | `stereo-inertial` | ステレオ画像とIMUを組み合わせる |

`config_file`には絶対パス、またはパッケージの`config/`内のファイル名を指定できます。省略時は`mono`に`config/mono.yaml`、`stereo`に`config/stereo.yaml`、`rgbd`に`config/rgb-d/RealSense_D435i.yaml`、`stereo-inertial`に`config/stereo_imu.yaml`を使います。これらはセンサに関係なく使える設定ではありません。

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

その他の設定もlaunchファイル内の既定値で変更できます。ウィンドウを開かない場合は`rviz`と`map_gui`を`false`に、シミュレータやrosbagの`/clock`を使う場合は`use_sim_time`を`true`にします。

## 入出力トピック

画像入力は`mono`、`stereo`、`rgbd`で`sensor_msgs/msg/Image`です。`mono`のカメラ情報は`sensor_msgs/msg/CameraInfo`、`stereo-inertial`の通常のIMU入力は`sensor_msgs/msg/Imu`です。画像の時刻とキャリブレーション設定が一致している必要があります。

| 出力トピック | 型 | 内容 |
| --- | --- | --- |
| `/orbslam3/map_points` | `sensor_msgs/msg/PointCloud2` | アクティブマップの点群 |
| `/orbslam3/current_frame` | `sensor_msgs/msg/Image` | 追跡に使用する画像 |
| `/orbslam3/odom` | `nav_msgs/msg/Odometry` | カメラの自己位置。追跡中に出力 |
| `/orbslam3/path` | `nav_msgs/msg/Path` | 自己位置の軌跡 |

## 地図の保存と自己位置推定

launchで表示される地図保存GUIの**Save**、または`/orbslam3/save_map`サービスで地図を保存できます。保存先は`map_dir`、初期名は`map_name`で指定します。`.osa`（地図）と`.yaml`（起動設定のコピー）が作成されます。

保存先を変更する場合は、`orbslam3.launch.py`の`map_dir`の既定値を編集します。

保存した地図での自己位置推定は`stereo`と`stereo-inertial`に対応します。保存時と同じ手法を指定してください。`map_file`には地図名、`.yaml`、または`.osa`のパスを指定できます。

自己位置推定を行う前に[orbslam3_localization.launch.py](launch/orbslam3_localization.launch.py)の`mode`、`map_dir`、`map_file`の既定値を編集し、入力トピックは`orbslam3.launch.py`に設定します。

```bash
ros2 launch orbslam3 orbslam3_localization.launch.py
```

## Int-Ball2で使う場合

同梱の`mono.yaml`、`stereo.yaml`、`stereo_imu.yaml`と一部の既定トピックはInt-Ball2シミュレータ向けです。`cameraR_link`が物理的に左側のため、ステレオの左入力は`/camera_right/image_raw`、右入力は`/camera_left/image_raw`です。

ステレオ＋IMUを使う場合は`orbslam3.launch.py`で`mode`を`stereo-inertial`、`imu_topic`を`/imu/imu`、`imu_msg_type`を`ib2`、`use_sim_time`を`true`にします。`ib2_msgs/msg/IMU`の変換には`ib2_msgs`が必要です。真値との位置合わせを使う場合は`iss_alignment`を`true`にし、別パッケージ`slam_iss_alignment`を用意します。詳しくは[Int-Ball2のステレオ＋IMU設定](docs/stereo_inertial_ib2.md)を参照してください。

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
