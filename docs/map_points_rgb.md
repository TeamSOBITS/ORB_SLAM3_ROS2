# /orbslam3/map_points のRGB8カラー化 設計企画書

## Context（背景と目的）

- 現状 `/orbslam3/map_points`（[orbslam3-visualization.cpp](../src/orbslam3-visualization.cpp) `PublishMapPoints`）は `xyz` のみの PointCloud2 で、RViz では FlatColor（単色）表示。
- 目的: 各MapPointに観測画像の画素色（RGB8）を持たせ、RViz の PointCloud2 表示で `Color Transformer: RGB8` によりカラー点群として見えるようにする。
- 制約: ORB-SLAM3 本体（`~/ORB_SLAM3`）は変更・ビルドしない。`MapPoint` は色を保持しないため、**色はROSラッパー側で画像からサンプリングしてキャッシュする**。

## 設計方針

### 1. 色の取得（ラッパー内キャッシュ）
- Track*() 直後に、`pSLAM->GetTrackedMapPoints()` と `pSLAM->GetTrackedKeyPointsUn()`（同インデックス対応、既存 `DrawTrackedFeatures` と同じ使い方）を取得。
- 各有効MapPointについてキーポイント座標 `pt / pSLAM->GetImageScale()` の画素を画像から読み取り、色キャッシュを更新。
  - 画像はSLAMに渡したものと同じ幾何（rectify後）。既定configは歪み0・imageScale 1なので `KeyPointsUn` 座標＝画素座標。
- キャッシュ: `std::unordered_map<long unsigned int /*MapPoint::mnId*/, ColorAcc>`。ポインタ再利用を避けるため `mnId` をキーにする。
  - `ColorAcc { uint32_t sum_r, sum_g, sum_b, n; }` の累積平均（複数視点で平滑化）。n が上限（例 20）に達したら更新停止して安定化・コスト抑制。
- 画像エンコーディング対応: `mono8`（r=g=b）、`rgb8`/`rgba8`、`bgr8`/`bgra8`。それ以外（16bit等）はサンプリングしない。
- サンプリングは購読者の有無に関係なく毎フレーム実行（RViz接続前に観測された点も色を持つように）。コストは追跡点数（数百点）程度。

### 2. PointCloud2 の生成
- フィールドを `setPointCloud2FieldsByString(2, "xyz", "rgb")` に変更（PCL互換: `rgb` は FLOAT32 にパックされた 0x00RRGGBB、RViz の RGB8 Transformer がそのまま解釈）。
- `PointCloud2Iterator<uint8_t> iter_r/g/b(cloud, "r"/"g"/"b")` で書き込み。
- キャッシュに色がない点は既定色（白 255,255,255 ＝ 従来表示に近い）で出力し、点を落とさない（Pangolinと同じ点集合を維持）。
- キャッシュの掃除: `PublishMapPoints` 内でアクティブマップに存在しない `mnId` のエントリを定期的（例: キャッシュサイズがアクティブ点数の2倍超）に削除。マップリセット時も自然に消える。

### 3. API（[orbslam3-visualization.hpp](../include/orbslam3-visualization.hpp)）
- 追加: `void UpdateMapPointColors(const cv::Mat &image, const std::string &encoding, ORB_SLAM3::System *pSLAM);`
  - Track*() の直後に呼ぶ（キーポイントがその画像のものである必要があるため）。
- private に色キャッシュと `SampleColor(...)` ヘルパを追加。
- `PublishMapPoints` のシグネチャは不変。

### 4. 各ノードの呼び出し変更
| ノード | 色取得に渡す画像 |
|---|---|
| mono ([monocular-slam-node.cpp:90](../src/monocular/monocular-slam-node.cpp#L90)) | `m_cvImPtr->image`, 入力encoding |
| rgbd ([rgbd-slam-node.cpp:57](../src/rgbd/rgbd-slam-node.cpp#L57)) | `cv_ptrRGB->image`, 入力encoding |
| stereo ([stereo-slam-node.cpp:234](../src/stereo/stereo-slam-node.cpp#L234)) | rectify後 `imLeft`, `cv_ptrLeft->encoding` |
| stereo-inertial ([stereo-inertial-node.cpp:199](../src/stereo-inertial/stereo-inertial-node.cpp#L199)) | **新規**: 左画像のカラー版 |

- stereo-inertial は `GetImage()` で MONO8 化しているため色が失われる。左画像を追加で `toCvShare(msgLeft)` し、`rgb8`/`bgr8` 等カラーなら `rectify` 時は同じ `M1l_, M2l_` で remap したカラー画像を `UpdateMapPointColors` に渡す（CLAHEは適用しない＝本来の色）。入力がmono8なら既存のグレー画像を渡す。
  - 購読者がいない時の余分な remap を避けたい場合でも、色は常時蓄積する方針なのでカラー remap は毎フレーム行う（800x800で軽微）。
- `/orbslam3/current_frame` の仕様（SLAMに渡した画像）は変更しない。
- stereo ノードの旧 `/stereo_slam/points`（白固定）は今回の対象外で触らない。

### 5. RViz 設定
- [rviz/orbslam3.rviz](../rviz/orbslam3.rviz) の MapPoints 表示を `Color Transformer: RGB8` に変更。

### 6. ドキュメント
- 本設計企画書を `docs/map_points_rgb.md` としてリポジトリに保存（日本語）。
- [include/orbslam3-visualization.hpp](../include/orbslam3-visualization.hpp) 冒頭のトピック説明コメントに rgb フィールドを追記。

## 変更ファイル
- `include/orbslam3-visualization.hpp`, `src/orbslam3-visualization.cpp`（主実装）
- `src/monocular/monocular-slam-node.cpp`, `src/rgbd/rgbd-slam-node.cpp`, `src/stereo/stereo-slam-node.cpp`, `src/stereo-inertial/stereo-inertial-node.cpp`（呼び出し追加）
- `rviz/orbslam3.rviz`, `docs/map_points_rgb.md`（新規）
- CMake/package.xml は変更不要（cv_bridge・sensor_msgs は既存依存）。ORB-SLAM3本体は変更なし。

## 既知の制約
- 歪み係数ありのmono設定では `KeyPointsUn` と生画像座標がずれる（既存の緑点描画と同じ制約）。既定configは歪み0のため影響なし。
- 色は「追跡フレームで観測されたときの色」の平均。一度も追跡フレームで見られていない点（ループ後のマージ点など）は白。

## 検証
1. `cd ~/colcon_ws && colcon build --packages-select orbslam3`（ORB-SLAM3本体はビルドしない）。
2. シミュレータ（Int-Ball2, rgb8 800x800）で `ros2 launch orbslam3 orbslam3.launch.py mode:=stereo-inertial ...` および `mode:=stereo` を起動。
3. `ros2 topic echo /orbslam3/map_points --field fields --once` で `x,y,z,rgb` を確認。
4. RViz で MapPoints がカラー表示されること、未観測点が白で残ること、点数が従来と同じことを確認。
5. トラッキングリセット後も点群・色が破綻しないこと（キャッシュ掃除）を確認。
