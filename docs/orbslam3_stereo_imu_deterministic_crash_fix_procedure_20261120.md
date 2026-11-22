# ORB-SLAM3 Stereo+IMU 決定的クラッシュ修正手順

作成日: 2026-11-20  
対象: Int-Ball2 微小重力設定の ORB-SLAM3 Stereo+IMU

## 1. 目的

補正済み Pattern 2 の共有入力bag再生で、ORB-SLAM3 Stereo+IMU が
`476.334 s` 付近で `SIGSEGV`（`exit code -11`）になる問題を、
**原因を特定して最小限の修正で解消**する。

修正後は、同じ共有bagを用いて、Stereo+IMU が測定区間全体
（`jaxa_A → B → A → C → A → D → A → Roll → A → Pitch → A → Yaw → A`）で
Pathを出力し続けられることを確認する。

## 2. 今回確定した事実

|項目|確認結果|
|---|---|
|入力|`shared_pattern2_corrected_attitude_input_20261120`|
|通常速度再生|Stereo+IMU が `476.334 s` で `exit code -11`|
|0.25倍再生|同じ `476.334 s`、同じFrame付近で再現|
|クラッシュ直前|`tracking_state=2`、`imu_initialized=true`、アクティブマップあり|
|マップリセット|0回|
|Stereo-only|同じbagで全区間のPath出力を確認済み|
|GSORB-SLAM RGB-D|同じbagで全区間のPath出力を確認済み|
|gdbでの停止位置|`Tracking::PredictStateIMU()` の `Tracking.cc:1855`|
|直接原因|`mCurrentFrame.mpImuPreintegratedFrame == nullptr` のまま `dT` を参照した|
|呼出し経路|`SyncWithImu → TrackStereo → Track → TrackWithMotionModel → PredictStateIMU`|
|第2停止位置|`Optimizer::PoseInertialOptimizationLastFrame()` の `Optimizer.cc:5091`|
|第2直接原因|`EdgeInertial` に `pFrame->mpImuPreintegratedFrame == nullptr` を渡した|

従って、これは真値評価器、真値TF、再生速度、またはLocal Inertial BAが直接の原因ではない。
**IMU積分区間が作られていないフレームを `PredictStateIMU()` が無条件に使用する実装不備**である。
このフレームに限り視覚モーションモデルへフォールバックし、同じ欠落値を使う
慣性姿勢最適化にも入らない最小修正とする。

## 3. 厳守事項

- シミュレータ真値 `/tf` を ORB-SLAM3 の入力・初期姿勢・地図座標補正・リセット後再整列に使わない。
- `iss_alignment:=false` と `realign_on_path_reset:=false` を維持する。
- 真値TFは、再生後の誤差計算専用のCSV記録に限定する。
- PLY、地図、画像bagを新規保存しない。
- 新しいIMU因子、真値フィードバック、全軌跡フィット、リセット後の座標接続を追加しない。
- **`./build.sh` は利用者が実行する。実施者は、利用者から明示的に依頼されない限り `./build.sh`、ORB-SLAM3本体のビルド、ROS 2ラッパーのビルドを実行しない。**
- 原因未確定の状態で `LocalInertialBA()` や慣性姿勢最適化を無効化して「完走」させない。そうするとStereo+IMU融合性能の評価にならない。

## 4. 確定した修正対象

修正対象は `ORB_SLAM3/src/Tracking.cc` の次の二箇所に限定する。

1. `Tracking::PredictStateIMU()`
   - `mpImuPreintegratedFromLastKF` と
     `mCurrentFrame.mpImuPreintegratedFrame` のnullを確認し、欠落時は `false` を返す。
2. `Tracking::TrackWithMotionModel()`
   - `PredictStateIMU()` が `false` のとき即時成功にせず、既存の
     `mVelocity * mLastFrame.GetPose()` による視覚モーションモデルへ進める。
3. `Optimizer::PoseInertialOptimizationLastFrame()` と
   `Optimizer::PoseInertialOptimizationLastKeyFrame()`
   - IMU積分ポインタ、前フレーム、前フレームの慣性制約が揃わない場合は
     `PoseOptimization()` を実行して終了する。
   - `EdgeInertial` を生成する前に検査するため、nullをEigen/g2oへ渡さない。

真値や評価結果はこの分岐条件に入力しない。IMU欠落フレームを捏造・補間せず、
視覚追跡だけでそのフレームを処理する。

## 5. Phase A: 原因位置を1関数へ絞る

### 5.1 ログの原則

一時ログは、関数の入口・出口と、ポインタ／サイズ／有限値の検証だけにする。
フレームごとの大量ログは再生負荷を変えるため、クラッシュ近傍だけに限定する。

共通ヘルパー例:

```cpp
static bool IsFinite(const Eigen::Vector3f& value)
{
    return value.allFinite();
}
```

### 5.2 `Tracking::TrackLocalMap()`

対象: `ORB_SLAM3/src/Tracking.cc`

`PoseInertialOptimizationLastFrame()` と
`PoseInertialOptimizationLastKeyFrame()` の直前・直後に次を一時追加する。

```cpp
cout << "ZeroGTrace: pose-opt begin frame=" << mCurrentFrame.mnId
     << " prev=" << (mCurrentFrame.mpPrevFrame != nullptr)
     << " imu_preint=" << (mCurrentFrame.mpImuPreintegratedFrame != nullptr)
     << endl;

// 既存の Optimizer::PoseInertialOptimization... 呼出し

cout << "ZeroGTrace: pose-opt end frame=" << mCurrentFrame.mnId << endl;
```

`mCurrentFrame.mpImuPreintegratedFrame` がnullなら、最適化関数を呼ばずに
「IMUプリ積分欠落」と記録し、そのフレームでは既存の視覚PoseOptimizationへ戻す。
nullをデリファレンスしないことが目的であり、真値や推定値の補完は行わない。

### 5.3 `LocalMapping::Run()`

対象: `ORB_SLAM3/src/LocalMapping.cc`

`LocalInertialBA()` の前に、最低限次を確認する。

```cpp
if (!mpCurrentKeyFrame || !mpCurrentKeyFrame->GetMap())
{
    cout << "ZeroGTrace: skip LocalInertialBA: null keyframe/map" << endl;
    b_doneLBA = true;
}
else
{
    cout << "ZeroGTrace: LocalInertialBA begin kf="
         << mpCurrentKeyFrame->mnId << endl;
    Optimizer::LocalInertialBA(/* 既存引数を変更せずに渡す */);
    cout << "ZeroGTrace: LocalInertialBA end kf="
         << mpCurrentKeyFrame->mnId << endl;
    b_doneLBA = true;
}
```

`mpCurrentKeyFrame` を局所変数へ退避してから使用し、入口と出口で
同じポインタを参照する。並行スレッドが現在キーフレームを差し替える可能性を
切り分けるためである。

### 5.4 `Optimizer::LocalInertialBA()` の入力検証

対象: `ORB_SLAM3/src/Optimizer.cc`

次だけを関数入口で検証し、欠落した場合はエラーを記録して安全にreturnする。

- `pKF != nullptr`
- `pMap != nullptr`
- `pKF->GetMap() == pMap`
- 慣性初期化済みであること
- 使用するキーフレームの `mpImuPreintegrated`、`mPrevKF`、`dT` が有効で有限であること
- pose、velocity、gyro bias、accelerometer bias にNaN/Infがないこと

入力が不正なら、BAを呼ばずにそのキーフレームをスキップする。
これは「正常な観測がない最適化」を防ぐ安全策であり、真値による代替値を作らない。
ただし、毎回スキップされる場合は修正成功ではない。原因として記録し、評価実験へ進まない。

## 6. Phase B: 原因別の最小修正

Phase A のログまたはデバッガで確定した原因だけを修正する。

|確定した原因|最小修正|してはいけないこと|
|---|---|---|
|プリ積分ポインタがnull|該当フレームの慣性最適化をスキップし、次の有効プリ積分まで視覚追跡を継続する|真値から姿勢・速度を代入しない|
|`dT <= 0`、NaN/Inf|当該IMUリンクを無効として初期化／BA対象から除外する|時刻を真値や固定値で書き換えない|
|`LocalInertialBA`のKeyFrame/Map不整合|ローカルに退避したKeyFrameとそのMapを同じロック範囲で使う|Map全体をリセットして隠さない|
|ZeroG初期化が不完全|`InitializeIMUZeroG()`が全リンク検証成功後のみ `SetImuInitialized()` を行うよう修正する|不完全な状態を強制的に初期化済みにしない|
|Optimizer内部のメモリ破壊|スタックトレースで該当配列・頂点の範囲を修正する|最適化全体を恒久的に無効化しない|

## 7. デバッグ情報付き再現（必要時のみ）

Phase Aで関数を一意に絞れない場合だけ、利用者がORB-SLAM3本体をデバッグ情報付きでビルドする。
ROS 2ラッパーは同じORB-SLAM3ライブラリを参照する構成にする。

推奨事項:

- 最適化は `-O0` または `-Og`、デバッグ情報は `-g`。
- 実行ファイルをgdbで起動し、`run` 後に `bt` と `thread apply all bt` を取得する。
- AddressSanitizerを使う場合はORB-SLAM3本体・依存ライブラリとの互換性を確認し、通常版とは別ビルドディレクトリを使う。
- 再現bag、設定YAML、ソースrevision、スタックトレース、最後の `ZeroGTrace` を同じ結果ディレクトリへ保存する。

デバッガ実行はクラッシュ地点の特定目的であり、性能値の取得には使わない。

## 8. ビルド後の段階確認

ビルドは利用者が行う。完了連絡後、以下を順に実施する。

1. **短い再現区間**
   - bagを開始から `476.334 s` を少し越えるまで再生する。
   - `SIGSEGV`がないこと、Path時刻が476.334秒を越えることを確認する。
2. **共有bag全区間（1.0倍）**
   - Stereo+IMUだけを起動する。
   - 圧縮左右画像を生画像へ復元する。
   - `iss_alignment:=false`、`realign_on_path_reset:=false` を確認する。
   - 生CSVにPath、TF、Waypoint、診断を保存する。

0.25倍再生は、1.0倍で全区間完走後に再生速度の影響を調べる場合だけ実施する。
クラッシュ修正の判定や通常速度の精度評価には使用しない。

## 9. 合格条件

次の全てを満たす場合のみ、Stereo+IMUを精度比較へ使用する。

- 再生終了までStereo+IMUプロセスがクラッシュしない。
- 最終Path時刻がbagの終端近傍まで到達する。
- `raw_pose_count > 0`、`path_reset_count = 0`。
- 診断で `imu_initialized=true` を確認でき、NaN/Inf検出がない。
- 全12移動区間に有効な推定値がある。
- 評価器が真値を初期SE(3)整列1回と時刻対応誤差計算以外に使っていない。
- 真値によるリセット後再整列、スケール合わせ、軌跡フィットをしていない。

不合格の場合は、そのrunを「Stereo+IMU融合として全区間評価不能」と記録する。
Stereo-onlyまたはGSORB-SLAMの結果で穴埋めせず、別手法の結果として保持する。

## 10. 実施記録テンプレート

### 修正後の実施結果（run05）

`evaluation_results/shared_pattern2_corrected_attitude_orbslam3_stereo_imu_rate100_run05_20261120/validation_report.md`
に結果を記録した。共有bagを1.0倍で完走し、476.368秒の停止地点を通過、
推定4,420件、reset 0回、NaN/Inf 0件、最終推定時刻681.069秒を確認した。
全12移動区間に推定値がある。IMU欠落時の視覚最適化は27フレームで発生し、慣性最適化へ復帰した。
受信時刻にホスト時刻が混入しているため、正式な到着後精度表にはbagに基づく正確なイベント時刻対応を別途行う。
クラッシュ修正の動作確認と精度評価の確定を区別する。

```text
対象ソースrevision:
修正した関数:
修正理由:
ビルド実施者・時刻:
短い再現区間: PASS / FAIL
476.334 s通過: PASS / FAIL
1.0倍全区間: PASS / FAIL
raw_pose_count:
path_reset_count:
最終pose時刻 [s]:
真値入力・補正を使用していない確認: PASS / FAIL
```
