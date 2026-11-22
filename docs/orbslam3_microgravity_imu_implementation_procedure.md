# ORB-SLAM3 Stereo+IMU 微小重力対応 実装・検証手順書

## 1. 目的

Int-Ball2の微小重力・低速運動環境で、ORB-SLAM3 Stereo+IMUが慣性初期化中に
アクティブマップを繰り返し切り替える問題へ対応する。

この変更の目的は、リセット表示を隠すことではない。次を満たすことを目的とする。

- 微小重力では観測できない重力方向を推定しない
- Stereoから得られる実スケールを維持する
- 低運動量だけを理由にマップを即時破棄しない
- 画像追跡を失った場合は誤ったposeを出し続けず、再ローカライズまたは無効状態へ移行する
- 計測開始から終了まで同一マップ座標系を維持し、累積誤差を評価可能にする
- 微小重力モードを無効にした場合は、標準ORB-SLAM3の動作を維持する

## 2. 対象と前提

### 2.1 対象構成

|項目|対象|
|---|---|
|ORB-SLAM3本体|`/home/rg-asus-01/ORB_SLAM3`|
|ROS 2ラッパー|`/home/rg-asus-01/colcon_ws/src/ORB_SLAM3_ROS2`|
|実行モード|Stereo+IMU|
|設定ファイル|`config/stereo_imu.yaml`|
|カメラ|Int-Ball2左右ステレオ、800×800|
|IMU|`/imu/imu`、約93 Hz|
|重力条件|微小重力、目標値0 m/s²|

現在の`stereo_imu.yaml`には`File.version`がないため、IMU設定は
`Tracking::ParseIMUParamFile()`で読み込まれる。

### 2.2 現在確認されている問題

- `IMU.fastInit: 1`は、最初の加速度変化チェックだけを省略する。
- `LocalMapping::Run()`の低運動量リセット条件は残っている。
- `GRAVITY_VALUE=0.0`でも、`InitializeIMU()`は`dirG`から重力方向を推定する。
- IMU初期化完了前に画像追跡を失うと、`Tracking.cc`から即時リセットされる経路がある。
- 現在の重力値はヘッダで0に固定され、通常重力モードへ簡単に戻せない。

## 3. 実装方針

変更は次の3段階に分ける。各段階でビルドと短時間試験を行い、原因を分離する。

|段階|変更|目的|
|---|---|---|
|A|設定、ログ、重力値の設定化|標準動作との切替と診断を可能にする|
|B|微小重力時の重力方向初期化と低運動量判定|周期的マップ切替を抑える|
|C|追跡喪失時の再ローカライズ猶予|一時的な画像追跡失敗でマップを破棄しない|

段階A～Cを一度に実装しない。段階ごとにgit commitまたはpatchを残し、どの変更が結果へ
影響したか追跡できるようにする。

## 4. 変更前の保存と基準値

### 4.1 変更状態を記録する

```bashros2 run intball2_programs move_relative -x 1.0
ros2 run intball2_programs move_relative -x -1.0
ros2 run intball2_programs move_relative -x 1.0
git -C ~/ORB_SLAM3 status --short
git -C ~/ORB_SLAM3 rev-parse HEAD
git -C ~/colcon_ws/src/ORB_SLAM3_ROS2 status --short
git -C ~/colcon_ws/src/ORB_SLAM3_ROS2 rev-parse HEAD
```

既存の未コミット変更を消去してはならない。変更対象ファイルの差分を別ファイルへ保存する。

```bash
git -C ~/ORB_SLAM3 diff -- include/ImuTypes.h src/ImuTypes.cc \
  include/Tracking.h src/Tracking.cc src/LocalMapping.cc > ~/orbslam3_before_microgravity.patch
```

### 4.2 変更前の基準値

次を記録する。

- パターン1: マップ切替16回
- パターン2: マップ切替98回
- 切替間隔中央値: パターン1約3.07秒、パターン2約3.23秒
- `stereo_imu.yaml`のSHA-256
- ORB-SLAM3本体とROS 2ラッパーのgit revision

## 5. 段階A: 微小重力設定と重力値の設定化

### 5.1 YAMLへ設定を追加する

`colcon_ws/src/ORB_SLAM3_ROS2/config/stereo_imu.yaml`へ追加する。

```yaml
# Int-Ball2 microgravity mode
IMU.microgravity: 1
IMU.Gravity: 0.0
IMU.ResetOnLowMotion: 0
IMU.RecentlyLostGraceTime: 5.0
```

意味:

|設定|既定値|意味|
|---|---:|---|
|`IMU.microgravity`|0|微小重力専用処理を有効化|
|`IMU.Gravity`|9.81|重力加速度の大きさ[m/s²]|
|`IMU.ResetOnLowMotion`|1|慣性初期化中の低運動量リセットを許可|
|`IMU.RecentlyLostGraceTime`|5.0|追跡喪失後に再ローカライズを試す猶予[s]|

これらは新規キーであり、YAMLへ書くだけでは機能しない。以下の読込処理を実装する。

### 5.2 `Tracking`へ設定メンバを追加する

対象: `~/ORB_SLAM3/include/Tracking.h`

追加する状態の例:

```cpp
bool mMicrogravity = false;
bool mResetOnLowMotion = true;
float mGravityMagnitude = 9.81f;

bool IsMicrogravity() const { return mMicrogravity; }
bool ResetOnLowMotion() const { return mResetOnLowMotion; }
float GravityMagnitude() const { return mGravityMagnitude; }
```

既定値は必ず標準ORB-SLAM3と同じ側にする。設定がないYAMLで微小重力モードを勝手に
有効化してはならない。

### 5.3 `ParseIMUParamFile()`で設定を読む

対象: `~/ORB_SLAM3/src/Tracking.cc`

`IMU.fastInit`の読込付近で、4キーを任意項目として読む。

実装上の注意:

- キーがない場合は既定値を使用し、設定ファイルエラーにしない。
- `IMU.Gravity`が負の場合は起動を失敗させる。
- `IMU.microgravity=1`かつ`IMU.Gravity`が十分0に近くない場合は警告または起動失敗とする。
- `IMU.RecentlyLostGraceTime`は、既存の`Tracking::time_recently_lost`へ設定する。重複メンバを作らない。
- 起動時に最終的な値を必ず1回ログ表示する。

期待するログ例:

```text
IMU mode: microgravity
IMU gravity magnitude: 0.0 m/s^2
IMU reset on low motion: false
IMU recently-lost grace time: 5.0 s
```

将来`File.version: "1.0"`形式のYAMLを使用する場合は、`Settings.h`、`Settings.cc`、
`Tracking::newParameterLoader()`にも同じキーを追加する。現在のInt-Ball2用YAMLでは
旧式の`ParseIMUParamFile()`経路が使われるため、まずこの経路を実装対象とする。

### 5.4 重力定数をハードコードから設定値へ変更する

現在の`~/ORB_SLAM3/include/ImuTypes.h`では、`GRAVITY_VALUE`が0に固定されている。
標準モードへ戻せるよう、宣言と定義を分離する。

`include/ImuTypes.h`の例:

```cpp
extern float GRAVITY_VALUE;
void SetGravityValue(float gravity_mps2);
```

`src/ImuTypes.cc`の例:

```cpp
float GRAVITY_VALUE = 9.81f;

void SetGravityValue(float gravity_mps2)
{
    GRAVITY_VALUE = gravity_mps2;
}
```

`Tracking::ParseIMUParamFile()`で設定確認後、画像処理開始前に1回だけ次を呼ぶ。

```cpp
IMU::SetGravityValue(mGravityMagnitude);
```

注意:

- 重力値はプロセス全体の共有値である。同一プロセス内で異なる重力設定のSystemを複数生成しない。
- 追跡開始後に値を変更しない。
- `G2oTypes.cc`など、既存の`IMU::GRAVITY_VALUE`参照が新しい変数を使用することを確認する。
- 通常重力設定で9.81、微小重力設定で0.0になる単体確認を行う。

## 6. 段階B: 微小重力用IMU初期化

### 6.1 速度計算と重力方向計算を分離する

対象: `~/ORB_SLAM3/src/LocalMapping.cc`の`LocalMapping::InitializeIMU()`

現在は同じループでキーフレーム速度と`dirG`を計算し、その後`dirG`を無条件に正規化する。
速度計算は残し、重力方向の決定だけをモードで分岐する。

概念例:

```cpp
// Existing loop: keep velocity initialization and dirG accumulation.
for (KeyFrame* pKF : vpKF)
{
    // Validate preintegration and dt first.
    // Compute keyframe velocities.
    // Accumulate dirG only for normal-gravity mode.
}

if (mpTracker->IsMicrogravity())
{
    mRwg = Eigen::Matrix3d::Identity();
    mScale = 1.0;
    std::cout << "Microgravity IMU init: Rwg=Identity, stereo scale=1" << std::endl;
}
else
{
    // Existing gravity-direction estimation.
}
```

微小重力では、加速度から重力方向を作らない。世界座標の向きは最初のStereoマップに従う。

### 6.2 通常重力側にゼロノルム防止を追加する

通常重力モードでも、次の前に`dirG.norm()`を確認する。

```cpp
dirG = dirG / dirG.norm();
```

ノルムが閾値未満の場合はNaNを生成せず、初期化を延期してログを出す。

```text
IMU initialization deferred: gravity direction is not observable
```

閾値はコードへ根拠なく固定せず、実際の値をログへ出して決定する。

### 6.3 Stereoスケールを固定する

Stereoは左右画像から実スケールを持つため、微小重力モードでは初期値を`mScale=1.0`とする。
最適化後にスケールが大きく変化した場合は警告を出す。

次をログへ保存する。

- 最適化前後の`mScale`
- `mRwg`
- gyro bias `mbg`
- accelerometer bias `mba`
- `dirG.norm()`
- 使用したキーフレーム数と時間幅

加速度バイアスと機体並進加速度は、運動が少ないと分離しにくい。微小重力モードでも、計測前の
十分な並進運動を不要にできるとは考えない。初期化運動は引き続き実施する。

### 6.4 低運動量リセットをモード分岐する

対象: `~/ORB_SLAM3/src/LocalMapping.cc`の次の条件

```cpp
if ((mTinit < 10.f) && (dist < 0.02))
```

変更方針:

```cpp
if (mpTracker->ResetOnLowMotion() &&
    (mTinit < 10.f) && (dist < 0.02f))
{
    // Existing reset request.
}
else if (mpTracker->IsMicrogravity() &&
         (mTinit < 10.f) && (dist < 0.02f))
{
    // Keep the visual map. Log that inertial initialization is deferred.
}
```

微小重力側ではマップを破棄せず、慣性初期化未完了であることを状態・ログへ出す。
同じ警告をフレームごとに出さないよう、初回と一定周期だけに制限する。

注意:

- `mbBadImu=true`を設定しない。
- VIBA完了を偽装しない。
- `GetIniertialBA2()`を強制的にtrueへ変更しない。
- 不十分なIMU状態を「初期化成功」として公開しない。

## 7. 段階C: 追跡喪失時の処理

### 7.1 最初の実装では既存処理を残して原因を確認する

段階Bだけでマップ切替が0になる場合、`Tracking.cc`の追跡喪失処理は変更しない。
変更範囲を増やさず、実際に次のログが発生した場合だけ段階Cへ進む。

```text
IMU is not or recently initialized. Reseting active map...
```

### 7.2 即時リセットを猶予付き再ローカライズへ変更する

対象: `~/ORB_SLAM3/src/Tracking.cc`の、`mState==OK`から追跡を失った処理。

微小重力モードでは、IMU初期化未完了だけを理由に同じフレームで
`ResetActiveMap()`を呼ばず、`RECENTLY_LOST`へ移行して再ローカライズを試す。

設計条件:

- 猶予時間は`IMU.RecentlyLostGraceTime`から読む。
- 猶予中は追跡成功していないposeをpublishしない。
- 回復した場合は同じmap IDと座標系を維持する。
- 猶予を超えて`LOST`になった場合は、無効状態を明示する。
- 新しいマップを作成する場合はmap ID変更イベントを必ず保存する。
- 切替前後の軌跡を自動で連結しない。

単に`ResetActiveMap()`行をコメントアウトするだけの変更は禁止する。

## 8. 診断出力の追加

ROS 2ラッパーから、最低限次をCSVへ保存できるようにする。

実装ではStereo+IMUラッパーが`/orbslam3/diagnostics`へ、各処理済みStereo
フレームの`tracking_state`、`map_id`、`imu_initialized`、`inertial_ba1`、
`inertial_ba2`を未加工文字列としてpublishする。生CSV記録器はこのtopicを
`slam_diagnostics_raw.csv`へそのまま保存する。診断値はSLAM内部の入力ではなく、
採否判定専用の出力である。

|項目|内容|
|---|---|
|tracking state|`NO_IMAGES_YET`、`NOT_INITIALIZED`、`OK`、`RECENTLY_LOST`、`LOST`|
|map ID|Atlasのアクティブmap識別子|
|origin keyframe ID|Path原点の変更確認|
|IMU init state|未初期化、BA1完了、BA2完了|
|matches/inliers|画像追跡品質の確認|
|bias|gyro、accelerometer bias|
|reset reason|low motion、tracking lost、timestamp、手動操作など|

標準出力と標準エラーもテキストへ保存する。真値は診断やSLAM内部判定へ入力しない。

## 9. ビルド

### 9.1 ORB-SLAM3本体

```bash
cd ~/ORB_SLAM3
./build.sh
```

次を確認する。

- `lib/libORB_SLAM3.so`が更新される
- `GRAVITY_VALUE`の多重定義・未定義エラーがない
- 通常重力設定と微小重力設定の両方で起動できる

### 9.2 ROS 2ラッパー

```bash
cd ~/colcon_ws
colcon build --packages-select orbslam3 --symlink-install
source install/setup.bash
```

ビルド後、実行バイナリが`~/ORB_SLAM3/lib/libORB_SLAM3.so`へリンクしていることを確認する。

```bash
ldd ~/colcon_ws/install/orbslam3/lib/orbslam3/stereo-inertial | grep ORB_SLAM3
```

## 10. 段階別試験

### 10.1 静的確認

1. `IMU.microgravity: 0`, `IMU.Gravity: 9.81`で標準モードのログを確認する。
2. `IMU.microgravity: 1`, `IMU.Gravity: 0.0`で微小重力ログを確認する。
3. 不正な負の重力値で起動が失敗することを確認する。
4. 微小重力初期化でpose、bias、`Rwg`にNaN/Infがないことを確認する。

### 10.2 短時間スモーク試験

1. シミュレータ、照明、カメラ、IMUを起動する。
2. ORB-SLAM3 Stereo+IMUを起動する。
3. 静止30秒、低速並進、回転を順に行う。
4. map ID、tracking state、IMU init stateを記録する。
5. セグメンテーション違反、クラッシュ、NaNがないことを確認する。

### 10.3 初期化運動試験

計測前に次を実行する。

```bash
ros2 run sobits_intball2_gnc move_relative_client -x 1.0
ros2 run sobits_intball2_gnc move_relative_client -x -1.0
ros2 run sobits_intball2_gnc move_relative_client -x 1.0
```

`intball2_programs move_relative`はgoal送信の受理だけで終了する実装があるため、初期化運動
には使用しない。上記クライアントはGNCの到着結果まで待つ。各移動後、真値TFが更新されて
いることを確認する。

確認項目:

- `end VIBA 2`または同等のBA2完了状態
- map IDが変化しない
- tracking stateが`OK`
- biasが有限値
- Stereo軌跡に不連続な回転・スケール変化がない

### 10.4 A/B切り分け試験

同一条件で次を別runとして実行する。

|run|モード|目的|
|---|---|---|
|A|ORB-SLAM3 Stereo|画像追跡のみの安定性確認|
|B|標準Stereo+IMU|変更前基準|
|C|微小重力Stereo+IMU|変更効果|

同時起動しない。正式比較では同じ経路、照明、GNC設定を使い、各runで独立した真値を保存する。

## 11. 正式再実験の採用条件

次をすべて満たすrunだけを累積誤差評価へ採用する。

- 計測開始から終了までmap IDが1つ
- Path generationの切替が0回
- 真値による途中再整列が0回
- tracking lost中のposeを補完していない
- NaN/Infが0件
- 入力画像・IMUの停止がない
- 初期整列後、同じSE(3)変換を最後まで使用
- 尺度補正と全軌跡フィッティングを行っていない

参考目標:

|指標|目標|
|---|---:|
|マップ切替回数|0|
|tracking state `OK`の時間カバー率|95%以上|
|最大pose欠測時間|別途実測し報告|
|初期化完了|計測開始前|

位置・姿勢誤差の合否閾値は、連続追跡が成立した後に決める。リセットを止めたことだけで
精度改善と判断しない。

## 12. 異常時の停止条件

次の場合は正式経路を継続せず、診断runとして終了する。

- pose、bias、`Rwg`、最適化結果にNaN/Infが出た
- 位置・姿勢が発散した
- tracking lost中にもposeを有効値としてpublishした
- map IDが切り替わったのにPathが連続して見える
- CPU使用率上昇やLocalMapping停止で入力キューが増え続けた
- 標準モードまで動作しなくなった

## 13. 元へ戻す方法

微小重力処理はYAMLで無効化できることを基本とする。

```yaml
IMU.microgravity: 0
IMU.Gravity: 9.81
IMU.ResetOnLowMotion: 1
```

この設定で標準処理へ戻らない場合は実装不備である。既存のユーザー変更を保持したまま、
段階ごとのcommitまたは保存したpatchを使って対象変更だけを戻す。作業ツリー全体への
`git reset --hard`は使用しない。

## 14. 実験報告での名称

微小重力対応後の方式を標準ORB-SLAM3と同一名称で報告しない。

推奨名称:

```text
ORB-SLAM3 Stereo+IMU microgravity variant
```

報告書には最低限次を記載する。

- 元にしたORB-SLAM3 revision
- 変更ファイルとpatch
- `IMU.microgravity`、`IMU.Gravity`などの設定値
- 初期化運動
- BA1/BA2完了時刻
- map ID切替回数
- tracking lost回数と時間
- 標準ORB-SLAM3から変更したリセット・初期化条件

## 15. 実装完了チェックリスト

- [ ] 新規設定の既定値が標準動作を維持する
- [ ] 重力値がYAMLから設定され、起動後に変化しない
- [ ] 微小重力時に`dirG`を正規化しない
- [ ] 通常重力時に`dirG`ゼロノルムを検出する
- [ ] Stereoスケールを1.0から不必要に変更しない
- [ ] 低運動量時にVIBA完了を偽装しない
- [ ] tracking lost時の無効poseをpublishしない
- [ ] map IDとreset reasonを保存する
- [ ] Stereo単独とのA/B試験を実施する
- [ ] パターン1と2でマップ切替0回を確認する
- [ ] 生CSVから累積誤差を再計算できる
- [ ] 変更内容を実験報告へ記載する

## 16. 関連資料

- [自力編集用コードガイド](orbslam3_microgravity_imu_code_edit_guide.md)
- [ORB-SLAM3 Stereo+IMU 実験の失敗原因と今後の方針](orbslam3_stereo_imu_experiment_failure_analysis_20261118.md)
- [ORB-SLAM3 / GSORB-SLAM リアルタイム評価手順](orbslam3_gsorb_realtime_truth_evaluation_procedure.md)
- [Int-Ball2 Stereo+IMU 起動・トラブルシューティング](stereo_inertial_ib2.md)
- `~/ORB_SLAM3/include/ImuTypes.h`
- `~/ORB_SLAM3/src/ImuTypes.cc`
- `~/ORB_SLAM3/include/Tracking.h`
- `~/ORB_SLAM3/src/Tracking.cc`
- `~/ORB_SLAM3/src/LocalMapping.cc`

