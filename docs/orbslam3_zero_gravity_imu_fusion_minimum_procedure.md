# ORB-SLAM3 Stereo+IMU 零重力融合: 比較実験向け最小実装手順

## 1. この手順で行うこと・行わないこと

目的は、ORB-SLAM3 Stereo+IMUが微小重力で**実際にIMUを融合**した状態で、
GSORB-SLAM RGB-Dとの比較実験を行えるようにすることである。

実装するのは次の3項目だけである。

1. 重力方向を推定する通常重力用の初期化・全体BAを、零重力用の最小初期化へ置換する。
2. 既存のフレーム慣性最適化と局所慣性BAを再有効化する。
3. どの経路でクラッシュするかをログで特定する。

新しいIMU因子、スケール推定器、ループ閉鎖、地図保存、PLY、rosbag、真値入力は追加しない。

## 2. 既存コードを再利用する根拠

新しい零重力因子は不要である。

`EdgeInertial`（`ORB_SLAM3/src/G2oTypes.cc`）は、pose・velocity・gyro bias・accel biasの
6頂点だけを結ぶ。重力は次の既存変数から得る。

```cpp
g << 0, 0, -IMU::GRAVITY_VALUE;
```

設定の`IMU.Gravity: 0.0`で`IMU::GRAVITY_VALUE=0`になるため、この既存因子は零重力の
状態遷移になる。

そのまま使用する関数:

- `Optimizer::PoseInertialOptimizationLastFrame()`
- `Optimizer::PoseInertialOptimizationLastKeyFrame()`
- `Optimizer::LocalInertialBA()`

零重力初期化で使用しない関数:

- `Optimizer::InertialOptimization()`
- `Optimizer::FullInertialBA()`

`InertialOptimization()`は`VertexGDir`と`EdgeInertialGS`を使い、重力方向を
推定するため、零重力では使用できない。`FullInertialBA()`は既存の`EdgeInertial`を
使うため零重力でも利用可能だが、本手順の最小初期化では実行しない。

## 3. 修正1: 零重力用の最小初期化

対象: `ORB_SLAM3/src/LocalMapping.cc`

`LocalMapping::InitializeIMU()`の冒頭で、微小重力時だけ`InitializeIMUZeroG()`へ分岐する。

```cpp
if (mpTracker->IsMicrogravity())
{
    InitializeIMUZeroG();
    return;
}
```

`InitializeIMUZeroG()`で実装する処理は以下に限定する。

1. 10個以上のキーフレーム、かつ最初から1秒以上の履歴を確認する。
2. 各キーフレームの`mpImuPreintegrated`、`mPrevKF`、`dT`、有限値を確認する。
3. 有効な隣接キーフレームの視覚位置差から初期速度を設定する。

```cpp
velocity = (position_current - position_previous) / dt;
```

4. ジャイロ・加速度バイアスをゼロで初期化する。
5. 全ての時間リンクが有効と確認できた場合のみ、最初のアンカーを含むキーフレームへ`bImu=true`を設定する。
6. 成功時にだけ`mpAtlas->SetImuInitialized()`と`UpdateFrameIMU()`を1回呼ぶ。
7. 有効／無効なプリ積分リンク数をログへ出す。

この最小初期化では`InertialOptimization()`、`FullInertialBA()`、`VertexGDir`、
`EdgeInertialGS`を呼ばない。

Stereoではスケールが既知なので`mScale=1.0`、`mRwg=Identity`でよい。これは真値の利用ではなく、
Stereo地図座標系を初期座標系として採用するだけである。

## 4. 修正2: 既存IMU融合を再有効化する

### 4.1 フレーム姿勢最適化

対象: `ORB_SLAM3/src/Tracking.cc`の`Tracking::TrackLocalMap()`

現在のクラッシュ回避版にある、次の条件を外す。

```cpp
|| mMicrogravity
```

これにより、初期化成功後の微小重力モードでも既存の
`PoseInertialOptimizationLastFrame()`または
`PoseInertialOptimizationLastKeyFrame()`が実行される。

### 4.2 局所慣性BA

対象: `ORB_SLAM3/src/LocalMapping.cc`の`LocalMapping::Run()`

現在の微小重力時の`LocalBundleAdjustment()`フォールバックを外し、既存の
`Optimizer::LocalInertialBA()`を使用する。

`LocalInertialBA()`は既に`EdgeInertial`を使う。新しい因子や重力方向頂点を追加しない。

## 5. 修正3: VIBA 1 / VIBA 2 は無効のままにする

対象: `LocalMapping::Run()`の`mTinit < 50.0f`ブロック

既存VIBA 1 / VIBA 2は、重力方向推定を含む初期化手順を再実行する。したがって、
次の既存分岐を維持する。

```cpp
if ((mTinit < 50.0f) && mbInertial && !mpTracker->IsMicrogravity())
{
    // 既存のVIBA 1 / VIBA 2
}
```

これはIMU融合を止めるものではない。フレーム単位と局所BAの`EdgeInertial`融合は有効である。

## 6. クラッシュ箇所の特定

以前の`SIGSEGV`は低運動量警告後、`LocalInertialBA()`を呼ぶ時間帯で発生した。しかし
`LocalInertialBA()`自体は重力方向を最適化しないため、原因を重力ゼロと断定しない。

再有効化する前に、次の一時ログを追加する。

```cpp
cout << "ZeroG: enter LocalInertialBA, kf=" << mpCurrentKeyFrame->mnId << endl;
Optimizer::LocalInertialBA(...);
cout << "ZeroG: leave LocalInertialBA, kf=" << mpCurrentKeyFrame->mnId << endl;
```

同様に以下の直前・直後にもログを置く。

- `PoseInertialOptimizationLastFrame()`
- `PoseInertialOptimizationLastKeyFrame()`
- `InitializeIMUZeroG()`

ログで呼び出しを1つに絞ってから、その内部だけを修正する。場所を絞れない場合にのみ、
作業者がデバッグ情報付きでORB-SLAM3本体をビルドし、スタックトレースを採取する。

## 7. 短時間確認と合格条件

ビルドは作業者が実行する。本手順ではビルドを実行しない。

以下の順に確認する。

1. 静止60秒: IMU受信とクラッシュなしを確認。キーフレーム数が足りない場合、静止だけでの初期化成功は要求しない。
2. `+X → -X → +X`: `InitializeIMUZeroG`成功と、`PoseInertialOptimization*`・`LocalInertialBA`の開始・終了ログを確認。
3. roll / pitch / yaw各30度: 姿勢追従とクラッシュなし。

比較実験へ進める条件:

- `imu_initialized=true`
- `PoseInertialOptimization*`および`LocalInertialBA`が少なくとも1回ずつ完走
- pose、velocity、biasにNaN/Infがない
- 真値をSLAM入力・補正に使っていない
- 移動中にSLAMノードがクラッシュまたはマップリセットしない
- 生CSV（SLAM pose、真値TF、診断、イベント、メタデータ）を保存できる

上記を満たさない場合は、ORB-SLAM3をStereo Visual SLAMフォールバックとしてのみ扱い、
Stereo+IMU融合性能の比較には使わない。
