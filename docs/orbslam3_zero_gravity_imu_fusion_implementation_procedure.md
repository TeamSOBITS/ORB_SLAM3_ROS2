# ORB-SLAM3 Stereo+IMU 零重力IMU融合 実装手順書

> 現在の実装対象は[比較実験向け最小実装手順](orbslam3_zero_gravity_imu_fusion_minimum_procedure.md)である。
> 本書の新規IMU因子・新規局所BAなどの案は保留し、最小実装で不足が確認された場合のみ検討する。

## 1. 目的と適用範囲

本書は、Int-Ball2シミュレータの微小重力環境で、ORB-SLAM3 Stereo+IMUの**IMU融合**を
実装するための手順書である。

本書作成時の`IMU.microgravity: 1`実装は、慣性最適化中のクラッシュを避けるため、
局所BAおよび姿勢最適化を視覚のみへ退避させている。この状態は追跡継続性の確認には使えるが、
IMU融合性能の評価には使えない。

本書の完了後に評価できるものは次である。

- ORB-SLAM3 Stereo+IMU（零重力IMU因子を用いる実装）
- GSORB-SLAM RGB-D

評価時には、両方式へシミュレータ真値を入力してはならない。真値は生CSVへ別記録し、
実験終了後の誤差算出だけに用いる。

## 2. 絶対に守る設計原則

1. `IMU.Gravity = 0.0`を既存の重力あり因子へ渡すだけの実装にしない。
2. 零重力用因子は、重力方向変数`VertexGDir`を持たない。
3. Stereoのスケールは既知なので、零重力の慣性最適化でスケールを推定しない。
4. 通常重力モードのソース経路は変更せず、`IMU.microgravity`で分岐する。
5. 暫定の視覚フォールバックを削除するのは、零重力因子の単体・結合試験に合格した後だけとする。
6. BA1/BA2を真の最適化なしに`true`へ設定してはならない。

## 3. 実装前の状態

### 3.1 対象ディレクトリ

|項目|場所|
|---|---|
|ORB-SLAM3本体|`/home/rg-asus-01/ORB_SLAM3`|
|ROS 2ラッパー|`/home/rg-asus-01/colcon_ws/src/ORB_SLAM3_ROS2`|
|Stereo+IMU設定|`colcon_ws/src/ORB_SLAM3_ROS2/config/stereo_imu.yaml`|
|既存の基本対応手順|`docs/orbslam3_microgravity_imu_implementation_procedure.md`|

### 3.2 既存の通常重力用クラス

|用途|主な既存コード|零重力での扱い|
|---|---|---|
|重力方向の状態|`VertexGDir` (`include/G2oTypes.h`)|使用しない|
|重力・スケールを含む因子|`EdgeInertialGS` (`G2oTypes.*`)|使用しない|
|局所慣性BA|`Optimizer::LocalInertialBA()`|零重力版を新設|
|姿勢慣性最適化|`PoseInertialOptimizationLast*()`|零重力版を新設|
|初期化|`LocalMapping::InitializeIMU()`|零重力分岐を新設|
|全体慣性BA|`FullInertialBA()`|零重力版を新設|

追記（最小実装を優先）: [比較実験向け最小実装手順](orbslam3_zero_gravity_imu_fusion_minimum_procedure.md)
を先に参照すること。既存の`LocalInertialBA`と`FullInertialBA`は`EdgeInertial`を使い、
重力方向の頂点を持たない。以前のクラッシュ原因はスタックトレースがないため未確定である。
この詳細設計の新規因子案は、既存因子を使った最小実装の試験で不足が判明した場合だけ検討する。

## 4. 零重力で用いる状態と残差

時刻`i`の状態を次とする。

```text
x_i = { R_i, p_i, v_i, b_gi, b_ai }
```

- `R_i`: 姿勢
- `p_i`: 位置
- `v_i`: 速度
- `b_gi`: ジャイロバイアス
- `b_ai`: 加速度計バイアス

IMUプリ積分値を`ΔR_ij`, `Δv_ij`, `Δp_ij`、時間差を`dt`とすると、零重力用の
慣性残差は概念的に次である。

```text
r_R = Log( ΔR_ij(b)^T * R_i^T * R_j )
r_v = R_i^T * (v_j - v_i) - Δv_ij(b)
r_p = R_i^T * (p_j - p_i - v_i * dt) - Δp_ij(b)
```

通常重力の`g * dt`および`0.5 * g * dt^2`の項は含めない。バイアス補正と、
ジャイロ・加速度バイアスのランダムウォーク制約は残す。

## 5. 実装の順序

各段階を別コミットまたは別patchにし、段階ごとに短時間試験を行う。一度に全変更を
入れない。ビルドは作業者が実施し、本手順の作成者は実行しない。

|段階|成果物|この段階で有効にするか|
|---|---|---|
|0|入力・キャリブレーションの確認|必須|
|1|`EdgeInertialZeroG`|単体試験のみ|
|2|`PoseInertialOptimizationZeroG`|短時間追跡|
|3|`LocalInertialBAZeroG`|短時間移動|
|4|`InitializeIMUZeroG`と`FullInertialBAZeroG`|初期化試験|
|5|ROS診断と生CSV|評価前確認|
|6|パターン1・2の再実験|全合格後|

## 6. 段階0: 入力・座標・ノイズの確認

コードを編集する前に、次を記録する。

### 6.1 必須確認項目

- `/imu/imu`の角速度単位が`rad/s`、加速度単位が`m/s^2`であること
- カメラ時刻とIMU時刻が同一のROS時刻基準であること
- IMU時刻が画像時刻を単調にまたぐこと
- `Tbc`（body/IMUからカメラへの外部パラメータ）が設定と実機モデルで一致すること
- IMUの各軸の向きと右手系がORB-SLAM3の座標定義と一致すること
- `IMU.NoiseGyro`、`IMU.NoiseAcc`、`IMU.GyroWalk`、`IMU.AccWalk`がIMU仕様または
  静止ログから得た値であること

### 6.2 生CSVで保存する入力根拠

評価用runとは別に、短時間の診断runで以下を保存する。

- 画像時刻一覧
- IMU時刻、角速度、加速度
- SLAM受信済みIMU件数、画像1枚あたりの統合IMU件数
- `Tbc`、IMU設定、コミットID

真値TFはここでもSLAMへ渡さず、必要なら別CSVへ保存するだけにする。

### 6.3 合格条件

- 画像間にIMUサンプルが継続的に存在する。
- 時刻逆行、長時間欠落、NaN/Infがない。
- 静止時のジャイロ平均・分散を確認できる。
- 加速度の大きさを「重力」と誤認しない。微小重力シミュレータにおける加速度は、主に推進・回転・センサノイズに由来する。

## 7. 段階1: 零重力慣性因子を追加する

### 7.1 編集ファイル

|ファイル|変更|
|---|---|
|`ORB_SLAM3/include/G2oTypes.h`|`EdgeInertialZeroG`を宣言|
|`ORB_SLAM3/src/G2oTypes.cc`|残差・ヤコビアンを実装|
|`ORB_SLAM3/include/Optimizer.h`|零重力最適化関数を宣言|

### 7.2 因子の頂点構成

`EdgeInertialZeroG`は既存の`EdgeInertial`と同じ6頂点を持たせる。

```text
0: VertexPose       (i)
1: VertexVelocity   (i)
2: VertexGyroBias   (i)
3: VertexAccBias    (i)
4: VertexPose       (j)
5: VertexVelocity   (j)
```

`VertexGDir`、`VertexScale`を頂点に追加しない。残差の次元は姿勢3、速度3、位置3の
合計9次元とする。

### 7.3 実装上の注意

- `IMU::Preintegrated`のバイアス補正済み`ΔR/Δv/Δp`、ヤコビアン、共分散を再利用する。
- 情報行列はプリ積分共分散の逆行列を用いる。ただし逆行列前に有限値と条件数を確認する。
- `dt <= 0`、非有限値、プリ積分ポインタなしの場合は因子を追加しない。件数をログへ出す。
- `G2oTypes.cc`の`EdgeInertialGS`をコピーして重力行列をゼロにするだけでは不十分である。
  `VertexGDir`自体と、その偏微分列を除去する。
- 通常重力用の`EdgeInertialGS`は変更しない。

### 7.4 単体試験

合成した2状態の値から、以下を確認する。

1. 一定速度・無回転・零バイアスなら残差がゼロに近い。
2. `p_j`または`v_j`だけをずらすと対応する残差が増える。
3. `R_j`だけを回すと姿勢残差が増える。
4. `IMU.Gravity=0`でも有限値の残差・ヤコビアン・情報行列になる。
5. 通常重力用因子の単体試験結果が変化しない。

## 8. 段階2: フレームごとの零重力姿勢最適化

### 8.1 新設する関数

対象: `ORB_SLAM3/include/Optimizer.h`、`ORB_SLAM3/src/Optimizer.cc`

```cpp
int PoseInertialOptimizationZeroGLastFrame(Frame* pFrame,
                                           bool bRecInit = false);
int PoseInertialOptimizationZeroGLastKeyFrame(Frame* pFrame,
                                              bool bRecInit = false);
```

既存の`PoseInertialOptimizationLastFrame()`および
`PoseInertialOptimizationLastKeyFrame()`を参照し、以下だけを変更する。

- `EdgeInertial`または重力方向に依存する因子を`EdgeInertialZeroG`へ置換する。
- 重力方向の頂点・更新を作らない。
- 視覚再投影誤差と零重力IMU残差を同一の最適化器に入れる。

### 8.2 `Tracking::TrackLocalMap()`の分岐

対象: `ORB_SLAM3/src/Tracking.cc`

零重力因子の段階2が合格するまでは、現在の視覚フォールバックを維持する。合格後にだけ
次のように切り替える。

```cpp
if (!mpAtlas->isImuInitialized() || mbOnlyTracking)
    Optimizer::PoseOptimization(&mCurrentFrame);
else if (mMicrogravity)
    inliers = mbMapUpdated
        ? Optimizer::PoseInertialOptimizationZeroGLastKeyFrame(&mCurrentFrame)
        : Optimizer::PoseInertialOptimizationZeroGLastFrame(&mCurrentFrame);
else
    // 既存の通常重力経路
```

### 8.3 合格条件

- 5分以上の短時間移動でプロセスが落ちない。
- 零重力分岐が実行された件数をログ・診断で確認できる。
- IMUを意図的に停止した場合、IMU因子数がゼロになるか、定義済みの安全な視覚フォールバックへ移る。
- IMUを停止しても真値を使用して推定を維持していない。

## 9. 段階3: 零重力局所慣性BA

### 9.1 新設する関数

対象: `Optimizer.h`、`Optimizer.cc`

```cpp
void LocalInertialBAZeroG(KeyFrame* pKF, bool* pbStopFlag, Map* pMap,
                          int& num_fixedKF, int& num_OptKF,
                          int& num_MPs, int& num_edges, bool bLarge);
```

既存の`LocalInertialBA()`から、次を置換・削除する。

- 慣性制約を`EdgeInertialZeroG`へ置換する。
- `VertexGDir`と重力方向に関する頂点・辺を追加しない。
- 速度・ジャイロバイアス・加速度バイアスの頂点とランダムウォーク辺は残す。
- カメラ再投影辺、外れ値判定、MapPoint更新の既存処理は維持する。

### 9.2 `LocalMapping::Run()`の切替

`mbInertial && map->isImuInitialized()`の分岐内で、次を実装する。

```cpp
if (mpTracker->IsMicrogravity())
    Optimizer::LocalInertialBAZeroG(...);
else
    Optimizer::LocalInertialBA(...);
```

現在の`LocalBundleAdjustment()`へのフォールバックは、この段階の試験に合格するまで削除しない。
切替を有効にする設定キーを追加する。

```yaml
IMU.UseZeroGFactors: 0  # 初期値は安全側
```

`IMU.microgravity=1`かつ`IMU.UseZeroGFactors=1`のときだけ零重力因子を使用する。

### 9.3 合格条件

- キーフレーム挿入、局所BA、追跡が連続して実行される。
- `SIGSEGV`、NaN、Inf、異常なMapPoint座標がない。
- 最適化前後の再投影誤差が悪化し続けない。
- IMU辺数、視覚辺数、外れ値数を記録できる。

## 10. 段階4: 零重力初期化と全体BA

### 10.1 初期化の考え方

Stereoでは初期スケールは視覚から得られる。微小重力では静止加速度から重力方向を決められないため、
`dirG`推定・`VertexGDir`推定は実行しない。

初期値は次とする。

|状態|初期値|
|---|---|
|姿勢|Stereo地図の初期座標系|
|位置|Stereo地図の初期座標系|
|速度|最初の複数キーフレームの視覚位置差、またはゼロ|
|ジャイロバイアス|静止区間統計値またはゼロ|
|加速度バイアス|静止区間統計値またはゼロ|
|スケール|`1.0`で固定|

### 10.2 新設する最適化関数

`InitializeIMU()`をそのまま改変せず、零重力分岐用に次を新設する。

```cpp
bool InitializeIMUZeroG(float priorGyroBias, float priorAccBias,
                        bool runFullBA);
void FullInertialBAZeroG(Map* pMap, int iterations,
                         bool* stopFlag, bool initialise);
```

実装要件:

- 最小キーフレーム数、最小時間、各プリ積分の`dt`を検証する。
- 無効なプリ積分リンクをスキップし、スキップ数を記録する。
- 零重力因子、バイアス事前分布、バイアスランダムウォーク、視覚辺を使う。
- 重力方向・スケール頂点を追加しない。
- 成功時だけ`Map::SetImuInitialized()`を呼ぶ。
- BA1/BA2は、零重力のFull BAが実際に完走して有限な更新値を得た場合だけ設定する。

### 10.3 初期化の成否基準

- 姿勢、位置、速度、バイアスが有限値である。
- 全プリ積分リンクのうち十分な割合（例: 90%以上）が有効である。
- 最適化後のコストが初期値より減少または同等である。
- `imu_initialized=true`だけで合格としない。`zero_g_factor_count > 0`と、
  `zero_g_initialization=success`を診断へ出す。

## 11. 段階5: 診断、記録、評価器

### 11.1 診断トピックへ追加する値

既存の`/orbslam3/diagnostics`へ、少なくとも次を追加する。

```text
microgravity_mode
zero_g_factors_enabled
zero_g_pose_factor_count
zero_g_local_ba_count
zero_g_initialization_state
zero_g_full_ba1_completed
zero_g_full_ba2_completed
imu_samples_received
imu_samples_integrated
```

`imu_initialized=true`と`zero_g_factors_enabled=true`は異なる意味なので、必ず両方を記録する。

### 11.2 生CSV

評価runで保存するもの:

- `slam_poses_raw.csv`: SLAMが出力した未整列pose
- `truth_tf_raw.csv`: `/tf`の`iss_body <- body`（評価専用）
- `slam_diagnostics_raw.csv`: 上記診断
- `waypoint_events_raw.csv`: START/ARRIVAL/FAIL
- `raw_metadata.json`: 設定、コミットID、入力トピック、座標系

保存しないもの:

- rosbag
- PLY
- 真値で座標補正済みのSLAM pose

### 11.3 オフライン評価

評価器は記録済みの生CSVだけを入力にする。SLAM実行中に真値で位置、姿勢、速度、バイアス、
地図座標を補正してはならない。評価時の初期SE(3)合わせは1回だけ固定し、全時刻へ同じ変換を
用いる。

## 12. 段階6: 実験へ進むための判定

### 12.1 短時間試験

以下を順に行う。

1. 静止60秒: IMU受信、有限値、プロセス継続を確認
2. `+X → -X → +X`: 加速度・速度の零重力因子を確認
3. roll / pitch / yaw各30度: 姿勢因子を確認
4. 停止・再移動: バイアス推定と追跡継続を確認
5. IMU停止試験: 安全な失敗状態または視覚フォールバックを確認

### 12.2 本実験へ進める条件

次を全て満たす場合だけ、パターン1・2の本計測へ進む。

- `zero_g_factors_enabled=true`
- 零重力姿勢最適化・局所BAが1回以上実行されている
- 初期化とBA1/BA2が実際の零重力最適化で成功している
- SLAMノードが移動中にクラッシュ・リセット・NaNを起こさない
- 真値をSLAM入力・補正に使用していない
- raw CSVが一式保存されている

どれか一つでも満たさない場合、結果は「Stereo Visual SLAMフォールバック」の結果として扱い、
Stereo+IMU融合性能の比較結果として報告しない。

## 13. 実装完了時の報告文

次の条件を満たした場合にだけ使用する。

> ORB-SLAM3 Stereo+IMUには、重力方向およびスケールを状態に含めない零重力IMU因子を実装した。SLAM入力はステレオ画像とIMUのみであり、シミュレータ真値は推定処理へ使用していない。位置・姿勢誤差は、実験後に生CSVへ保存した共通真値との比較により算出した。

未完了の場合は、次の表現を使用する。

> ORB-SLAM3は零重力IMU因子が未実装のため、通常重力向け慣性最適化を無効化したStereo Visual SLAMフォールバックとして評価した。本結果はIMU融合性能の比較ではない。
