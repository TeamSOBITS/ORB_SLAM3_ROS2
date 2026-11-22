# ORB-SLAM3 微小重力IMU対応 コード編集ガイド

## 1. この文書の使い方

この文書は、ORB-SLAM3本体を自力で編集するための、現在のソースに対応した編集位置と
コード例を示す。実際のソースは本書作成時点では変更していない。

最初は次の4項目だけを実装する。

1. YAML設定の追加・読込
2. 重力値のハードコード解消
3. 微小重力時の重力方向推定停止
4. 低運動量による周期的リセットの分岐

追跡喪失処理の変更は、上記を実装しても`IMU is not or recently initialized`が出る場合だけ
行う。一度にすべて変更すると原因を切り分けられない。

## 2. 編集するファイル

|順序|ファイル|変更内容|
|---:|---|---|
|1|`colcon_ws/src/ORB_SLAM3_ROS2/config/stereo_imu.yaml`|微小重力設定|
|2|`ORB_SLAM3/include/ImuTypes.h`|重力値のextern宣言|
|3|`ORB_SLAM3/src/ImuTypes.cc`|重力値の実体とsetter|
|4|`ORB_SLAM3/include/Tracking.h`|設定保持メンバとgetter|
|5|`ORB_SLAM3/src/Tracking.cc`|YAML読込と重力値設定|
|6|`ORB_SLAM3/include/LocalMapping.h`|警告抑制フラグ|
|7|`ORB_SLAM3/src/LocalMapping.cc`|重力方向初期化とリセット分岐|

## 3. 編集前の確認

作業ツリーに既存変更があるため、全体をリセットしない。

```bash
git -C ~/ORB_SLAM3 status --short
git -C ~/colcon_ws/src/ORB_SLAM3_ROS2 status --short
```

対象ファイルだけ差分を保存する。

```bash
git -C ~/ORB_SLAM3 diff -- \
  include/ImuTypes.h src/ImuTypes.cc \
  include/Tracking.h src/Tracking.cc \
  include/LocalMapping.h src/LocalMapping.cc \
  > ~/orbslam3_microgravity_before.patch
```

## 4. `stereo_imu.yaml`

対象:

```text
~/colcon_ws/src/ORB_SLAM3_ROS2/config/stereo_imu.yaml
```

`IMU.fastInit: 1`の直後へ追加する。

```yaml
# Int-Ball2 microgravity mode
IMU.microgravity: 1
IMU.Gravity: 0.0
IMU.ResetOnLowMotion: 0
IMU.RecentlyLostGraceTime: 5.0
```

このYAMLには`File.version: "1.0"`がないため、現在は
`Tracking::ParseIMUParamFile()`が設定を読む。

## 5. `ImuTypes.h`

対象:

```text
~/ORB_SLAM3/include/ImuTypes.h
```

`namespace IMU`直後にある現在のコード:

```cpp
// Int-Ball2 (ISS microgravity): original value 9.81, see ImuTypes.h.orig
const float GRAVITY_VALUE=0.0;
```

を次で置き換える。

```cpp
// Process-wide gravity magnitude [m/s^2]. Set once before tracking starts.
extern float GRAVITY_VALUE;
void SetGravityValue(float gravity_mps2);
```

理由:

- ヘッダの`const float`では重力値が全ビルドで0に固定される。
- `extern`にして実体を1か所へ置けば、起動時設定で0または9.81を選べる。
- `G2oTypes.cc`などの既存`IMU::GRAVITY_VALUE`参照をそのまま維持できる。

## 6. `ImuTypes.cc`

対象:

```text
~/ORB_SLAM3/src/ImuTypes.cc
```

`namespace IMU`の直後、現在の`const float eps = 1e-4;`より前へ追加する。

```cpp
float GRAVITY_VALUE = 9.81f;

void SetGravityValue(float gravity_mps2)
{
    GRAVITY_VALUE = gravity_mps2;
}

const float eps = 1e-4;
```

既存の`const float eps = 1e-4;`は重複しないよう、上記ブロック内の1つだけにする。

## 7. `Tracking.h`

対象:

```text
~/ORB_SLAM3/include/Tracking.h
```

公開領域にある現在の次の行を探す。

```cpp
bool mFastInit = false;
```

その直後へ追加する。

```cpp
// Int-Ball2 microgravity configuration.
bool mMicrogravity = false;
bool mResetOnLowMotion = true;
float mGravityMagnitude = 9.81f;

bool IsMicrogravity() const
{
    return mMicrogravity;
}

bool ResetOnLowMotion() const
{
    return mResetOnLowMotion;
}

float GravityMagnitude() const
{
    return mGravityMagnitude;
}
```

`LocalMapping`は既に`Tracking* mpTracker`を持っているため、このgetter経由で設定を参照できる。
新しいグローバル設定クラスは不要である。

## 8. `Tracking.cc`: YAML読込

対象:

```text
~/ORB_SLAM3/src/Tracking.cc
```

`Tracking::ParseIMUParamFile()`内の次のコードを探す。

```cpp
if(mFastInit)
    cout << "Fast IMU initialization. Acceleration is not checked \n";

if(b_miss_params)
{
    return false;
}
```

この2つの`if`の間へ次を追加する。

```cpp
    // Optional microgravity parameters. Defaults preserve standard ORB-SLAM3.
    node = fSettings["IMU.microgravity"];
    mMicrogravity = false;
    if(!node.empty())
    {
        if(node.isInt())
            mMicrogravity = node.operator int() != 0;
        else
        {
            std::cerr << "*IMU.microgravity must be 0 or 1*" << std::endl;
            b_miss_params = true;
        }
    }

    node = fSettings["IMU.Gravity"];
    mGravityMagnitude = 9.81f;
    if(!node.empty())
    {
        if(node.isReal())
            mGravityMagnitude = static_cast<float>(node.real());
        else if(node.isInt())
            mGravityMagnitude = static_cast<float>(node.operator int());
        else
        {
            std::cerr << "*IMU.Gravity must be a number*" << std::endl;
            b_miss_params = true;
        }
    }

    // Default: reset in standard mode, keep the map in microgravity mode.
    mResetOnLowMotion = !mMicrogravity;
    node = fSettings["IMU.ResetOnLowMotion"];
    if(!node.empty())
    {
        if(node.isInt())
            mResetOnLowMotion = node.operator int() != 0;
        else
        {
            std::cerr << "*IMU.ResetOnLowMotion must be 0 or 1*" << std::endl;
            b_miss_params = true;
        }
    }

    node = fSettings["IMU.RecentlyLostGraceTime"];
    if(!node.empty())
    {
        if(node.isReal())
            time_recently_lost = node.real();
        else if(node.isInt())
            time_recently_lost = node.operator int();
        else
        {
            std::cerr << "*IMU.RecentlyLostGraceTime must be a number*" << std::endl;
            b_miss_params = true;
        }
    }

    if(mGravityMagnitude < 0.0f)
    {
        std::cerr << "*IMU.Gravity must not be negative*" << std::endl;
        b_miss_params = true;
    }

    if(time_recently_lost <= 0.0)
    {
        std::cerr << "*IMU.RecentlyLostGraceTime must be positive*" << std::endl;
        b_miss_params = true;
    }

    if(mMicrogravity && std::fabs(mGravityMagnitude) > 1e-6f)
    {
        std::cerr << "*Microgravity mode requires IMU.Gravity: 0.0*" << std::endl;
        b_miss_params = true;
    }
```

`std::fabs`を使用するため、`Tracking.cc`先頭のinclude群へ追加する。

```cpp
#include <cmath>
```

続いて、既存の次の処理:

```cpp
if(b_miss_params)
{
    return false;
}
```

の直後へ追加する。

```cpp
    IMU::SetGravityValue(mGravityMagnitude);

    cout << "IMU mode: "
         << (mMicrogravity ? "microgravity" : "standard gravity") << endl;
    cout << "IMU gravity magnitude: " << mGravityMagnitude << " m/s^2" << endl;
    cout << "IMU reset on low motion: "
         << (mResetOnLowMotion ? "true" : "false") << endl;
    cout << "IMU recently-lost grace time: "
         << time_recently_lost << " s" << endl;
```

この位置なら、不正設定ではsetterを呼ばず、正常設定だけをプロセス共有値へ反映できる。

## 9. `LocalMapping.h`

対象:

```text
~/ORB_SLAM3/include/LocalMapping.h
```

次の行を探す。

```cpp
float mTinit;
```

直後へ追加する。

```cpp
bool mbLowMotionWarningPrinted;
```

これは低運動量状態の警告を毎フレーム出さないためのフラグである。

## 10. `LocalMapping.cc`: 警告フラグ初期化

対象:

```text
~/ORB_SLAM3/src/LocalMapping.cc
```

include群へ追加する。

```cpp
#include <cmath>
```

コンストラクタ内の次の行:

```cpp
mTinit = 0.f;
```

の直後へ追加する。

```cpp
mbLowMotionWarningPrinted = false;
```

`LocalMapping::ResetIfRequested()`には`mTinit = 0.f;`が2か所ある。それぞれの直後にも追加する。

```cpp
mbLowMotionWarningPrinted = false;
```

## 11. `LocalMapping.cc`: 低運動量リセット

`LocalMapping::Run()`内の現在のコード:

```cpp
if(!mpCurrentKeyFrame->GetMap()->GetIniertialBA2())
{
    if((mTinit<10.f) && (dist<0.02))
    {
        cout << "Not enough motion for initializing. Reseting..." << endl;
        unique_lock<mutex> lock(mMutexReset);
        mbResetRequestedActiveMap = true;
        mpMapToReset = mpCurrentKeyFrame->GetMap();
        mbBadImu = true;
    }
}
```

を次で置き換える。

```cpp
if(!mpCurrentKeyFrame->GetMap()->GetIniertialBA2())
{
    if((mTinit < 10.f) && (dist < 0.02f))
    {
        if(mpTracker->ResetOnLowMotion())
        {
            cout << "Not enough motion for initializing. Reseting..." << endl;
            unique_lock<mutex> lock(mMutexReset);
            mbResetRequestedActiveMap = true;
            mpMapToReset = mpCurrentKeyFrame->GetMap();
            mbBadImu = true;
        }
        else if(!mbLowMotionWarningPrinted)
        {
            cout << "Microgravity: low motion detected; keeping visual map "
                 << "and deferring inertial BA2" << endl;
            mbLowMotionWarningPrinted = true;
        }
    }
}
```

重要:

- `GetIniertialBA2()`を強制的にtrueへしない。
- `mbBadImu`をtrueへしない。
- 初期化完了を偽装しない。
- 計測前の十分な並進運動は引き続き必要である。

## 12. `LocalMapping.cc`: 重力方向初期化

`LocalMapping::InitializeIMU()`内の、次で始まるブロックを探す。

```cpp
// Compute and KF velocities mRwg estimation
if (!mpCurrentKeyFrame->GetMap()->isImuInitialized())
```

この`if`ブロック全体を次で置き換える。直後の既存`else`、`mScale=1.0;`は残す。

```cpp
    // Compute keyframe velocities. Estimate gravity direction only in
    // standard-gravity mode.
    if (!mpCurrentKeyFrame->GetMap()->isImuInitialized())
    {
        Eigen::Vector3f dirG = Eigen::Vector3f::Zero();

        for(vector<KeyFrame*>::iterator itKF = vpKF.begin();
            itKF != vpKF.end(); ++itKF)
        {
            KeyFrame* pKF = *itKF;
            if(!pKF->mpImuPreintegrated || !pKF->mPrevKF)
                continue;

            const float dt = pKF->mpImuPreintegrated->dT;
            if(dt <= 1e-6f || !std::isfinite(dt))
                continue;

            if(!mpTracker->IsMicrogravity())
            {
                dirG -= pKF->mPrevKF->GetImuRotation() *
                        pKF->mpImuPreintegrated->GetUpdatedDeltaVelocity();
            }

            const Eigen::Vector3f vel =
                (pKF->GetImuPosition() - pKF->mPrevKF->GetImuPosition()) / dt;
            pKF->SetVelocity(vel);
            pKF->mPrevKF->SetVelocity(vel);
        }

        if(mpTracker->IsMicrogravity())
        {
            // There is no observable gravity direction in microgravity.
            mRwg = Eigen::Matrix3d::Identity();
            cout << "Microgravity IMU init: Rwg=Identity" << endl;
        }
        else
        {
            const float dirGNorm = dirG.norm();
            if(!std::isfinite(dirGNorm) || dirGNorm < 1e-6f)
            {
                cout << "IMU initialization deferred: gravity direction "
                     << "is not observable" << endl;
                bInitializing = false;
                return;
            }

            dirG /= dirGNorm;
            const Eigen::Vector3f gI(0.0f, 0.0f, -1.0f);
            const Eigen::Quaternionf qwg =
                Eigen::Quaternionf::FromTwoVectors(gI, dirG);
            mRwg = qwg.toRotationMatrix().cast<double>();
        }

        mTinit = mpCurrentKeyFrame->mTimeStamp - mFirstTs;
    }
```

置換後の構造が次になることを確認する。

```cpp
if (!map->isImuInitialized())
{
    // 上記の新しい処理
}
else
{
    // 既存: Identity、既存bias読込
}

mScale = 1.0;
Optimizer::InertialOptimization(...);
```

`mScale=1.0`はStereoの実スケール初期値として残す。

## 13. ここまでで一度ビルドする

```bash
cd ~/ORB_SLAM3
./build.sh

cd ~/colcon_ws
colcon build --packages-select orbslam3 --symlink-install
source install/setup.bash
```

共有ライブラリを確認する。

```bash
ldd ~/colcon_ws/install/orbslam3/lib/orbslam3/stereo-inertial \
  | grep ORB_SLAM3
```

期待値:

```text
/home/rg-asus-01/ORB_SLAM3/lib/libORB_SLAM3.so
```

## 14. 起動確認

起動ログに次が出ることを確認する。

```text
Fast IMU initialization. Acceleration is not checked
IMU mode: microgravity
IMU gravity magnitude: 0 m/s^2
IMU reset on low motion: false
Microgravity IMU init: Rwg=Identity
```

確認項目:

- NaN/Infがない
- `Not enough motion for initializing. Reseting...`が反復しない
- `/orbslam3/path`のgenerationが増えない
- `end VIBA 2`まで進む
- map IDが変わらない
- tracking stateが`OK`

## 15. それでも追跡喪失リセットが出る場合だけ行う変更

対象ログ:

```text
IMU is not or recently initialized. Reseting active map...
```

`Tracking.cc`のこの部分:

```cpp
if(!pCurrentMap->isImuInitialized() ||
   !pCurrentMap->GetIniertialBA2())
{
    cout << "IMU is not or recently initialized. Reseting active map..." << endl;
    mpSystem->ResetActiveMap();
}
```

を次へ変更する。

```cpp
if(!pCurrentMap->isImuInitialized() ||
   !pCurrentMap->GetIniertialBA2())
{
    if(mMicrogravity)
    {
        cout << "Microgravity: IMU initialization incomplete; "
             << "entering RECENTLY_LOST without immediate map reset" << endl;
    }
    else
    {
        cout << "IMU is not or recently initialized. Reseting active map..." << endl;
        mpSystem->ResetActiveMap();
    }
}
```

この変更は即時リセットを止めるだけであり、既存の`RECENTLY_LOST`処理が完全な画像再ローカライズを
行うことを保証しない。変更後は次を必ず確認する。

- 追跡失敗中に古いposeを有効値としてpublishしていない
- `time_recently_lost`経過後に`LOST`へ移行する
- 回復不能時に無限に`RECENTLY_LOST`へ留まらない
- 同じmap IDで回復できない場合はrunを無効にする

この変更でも不十分な場合、`RECENTLY_LOST`中に`Relocalization()`を行う設計が別途必要になる。
安易に追加せず、tracking state、matches/inliers、map IDを保存してから判断する。

## 16. 自分で編集するときの推奨順序

1. `ImuTypes.h/.cc`だけ変更してビルドする。
2. `Tracking.h/.cc`へ設定読込を追加してビルドする。
3. 標準設定9.81と微小重力設定0.0のログを確認する。
4. `LocalMapping.h/.cc`の低運動量分岐を追加してビルドする。
5. `InitializeIMU()`の重力方向分岐を追加してビルドする。
6. 短時間の静止・並進試験を行う。
7. 必要な場合だけ`Tracking.cc`の即時リセットを変更する。
8. パターン1で確認してからパターン2を実施する。

各段階で差分を確認する。

```bash
git -C ~/ORB_SLAM3 diff --check
git -C ~/ORB_SLAM3 diff --stat
```

## 17. 変更してはいけない方法

- `ResetActiveMap()`をすべてコメントアウトする
- `GetIniertialBA2()`を常にtrueにする
- tracking lost中のposeを直前値で補完する
- マップ切替後にシミュレータ真値で再整列する
- NaNを0へ置換して処理を続ける
- 標準重力と微小重力を同じ名称・同じ設定として報告する

## 18. 関連文書

- [微小重力対応 実装・検証手順書](orbslam3_microgravity_imu_implementation_procedure.md)
- [実験の失敗原因と今後の方針](orbslam3_stereo_imu_experiment_failure_analysis_20261118.md)
- [リアルタイム評価手順](orbslam3_gsorb_realtime_truth_evaluation_procedure.md)

