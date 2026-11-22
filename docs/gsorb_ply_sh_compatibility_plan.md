# GSORB Gaussian PLYのSH属性互換性調査・修正案

## 1. 目的と実装状況

GSORB-SLAM Stereoノードが保存する`GaussianModel.ply`をブラウザの3D Gaussian Splatting viewerで開くと、Spherical Harmonics（SH）の基本色属性がないというエラーになる。保存ファイルとGSORB本体の出力処理を調査し、既存GSORBコアの再ビルドを避けるwrapper側変換を実装した。

## 2. 現状調査

### 2.1 保存済みファイル

調査時の[`GaussianModel.ply`](../../gsorb_ros2/config/GaussianModel.ply)のヘッダーは次のとおり。

```text
format binary_little_endian 1.0
element vertex 147625
property float x
property float y
property float z
property float rgb_0
property float rgb_1
property float rgb_2
property float opacity
property float scale_0
property float scale_1
property float scale_2
property float rot_0
property float rot_1
property float rot_2
property float rot_3
end_header
```

PLYのコンテナ形式と座標・不透明度・scale・rotationらしき値はあります。一方、標準的な3DGS PLYでSHのDC色係数を表す`f_dc_0`、`f_dc_1`、`f_dc_2`はなく、`rgb_0`、`rgb_1`、`rgb_2`というGSORB独自名になっています。調査対象ファイルには`f_rest_*`もありません。

### 2.2 GSORBの出力コード

GSORB本体の`src/Utils.cc`にある`ConstructListAttributes()`は、属性名を`x/y/z`、`rgb_0..2`、`opacity`、`scale_0..2`、`rot_0..3`として生成します。そのまま`WriteOutputPly()`へ渡してPLYを書き出すため、別の属性名への変換処理はありません。

`Gaussian::AddGaussianPoints()`は画像から得た色を`mRgb`として保持します。RenderのGaussian初期化では画像色を0〜1に正規化して`PointCloud.Colors`へ格納します。GSORB側の保存処理はこの3色成分を`rgb_*`として書き出しており、調査した実装では高次SH係数`f_rest_*`を保存していません。したがって現状ファイルは、3DGS viewerが期待するSH PLY schemaと属性名・色表現が一致していません。

RVizSplat内のPLY readerも`f_dc_0..2`を参照します。属性がない場合は0を使う実装なので、ファイルをparseできても色が正しく出ない可能性があります。ブラウザviewerのエラーは、現PLYの`rgb_*`とviewerが要求する`f_dc_*`の不一致で説明できます。

## 3. wrapper側の互換変換

**GSORB本体のPLY出力は変更せず、ROS 2 wrapperが保存後に標準3DGS互換PLYを別名で生成する。**

例:

```text
GSORB出力（保持）: GaussianModel.ply
互換出力（追加）: GaussianModel_3dgs.ply
```

こうすればGSORB独自PLYを保持しつつ、viewerへ渡す互換ファイルを生成できます。変換処理は`gsorb_ros2`側へ追加し、`colcon build --packages-select gsorb_ros2 ...`だけで反映できる形にします。GSORB本体の`build.sh`は実行しません。

### 3.1 頂点属性の変換

| 現在の属性 | 互換PLY側 | 方針 |
| --- | --- | --- |
| `x`, `y`, `z` | 同名 | そのままコピー |
| `rgb_0`, `rgb_1`, `rgb_2` | `f_dc_0`, `f_dc_1`, `f_dc_2` | 0〜1の直接RGBをSH DC係数へ変換 |
| `opacity` | `opacity` | GSORB出力値はlogit表現として保持。viewer側でsigmoidする前提 |
| `scale_0..2` | 同名 | log scaleを保持。viewer側でexpする前提 |
| `rot_0..3` | 同名 | quaternionを保持。要素順と正規化をviewerで確認 |
| normals | `nx`, `ny`, `nz` | 0を追加 |
| `f_rest_*` | `f_rest_0..44` | 0を追加し、一般的なdegree 3 schemaにする。方向依存色は含まない |

RVizSplatの実装では、DC係数から色を`RGB = clamp(0.2820947918 × f_dc + 0.5, 0, 1)`として復元します。現在の`rgb_*`が直接RGB値であることを前提に、互換PLYには次の逆変換値を格納します。

```text
f_dc_i = (rgb_i - 0.5) / 0.2820947918
```

この変換はproperty名だけを`rgb_*`から`f_dc_*`へ変更する方法とは異なります。名前だけを変えると、SH係数として解釈した時の色が変わるため、値も変換します。

> `rgb_*`が0〜1の直接色である前提はGSORBの初期化コードから確認しています。保存PLYの全頂点に対する有限値・範囲とRGB/BGR順を確認し、少数点のDC逆変換結果も比較してから正式化します。色のR/Bが逆に見える場合は、入力image encodingと内部channel順を別途確認します。

### 3.2 変換処理の実装内容

[`gsorb_ply_to_3dgs.py`](../../gsorb_ros2/scripts/gsorb_ply_to_3dgs.py)を追加し、Stereo wrapperのshutdown後に自動実行する。

1. binary little-endian PLYのvertex propertyをヘッダーから読み、値のbyte offsetを決める。property順は固定値で仮定しない。
2. 必須属性、float32形式、頂点数とbinary data長を検証する。
3. 入力PLYは上書きしない。互換出力はtemporary fileへstream書込みしてからatomic renameする。
4. `nx/ny/nz`と`f_rest_0..44`を0として書き出す。
5. 元PLY保存後に変換し、`save_ply:=false`では変換しない。
6. 変換失敗時は元のPLYを保持し、エラーをROS logに出す。
7. 手動変換でも同じscriptを利用できる。

出力ファイル:

```text
GaussianModel.ply          # GSORB元schema（rgb_*）
GaussianModel_3dgs.ply     # viewer向けschema（f_dc_*、f_rest_*）
```

互換PLYは頂点あたり62個のfloat32値となるため、元PLYより大きくなる。

## 4. 別案と選択理由

### A. Viewer側を`rgb_*`も受け付けるよう変更

Viewer独自対応としては可能ですが、対象viewerごとに変更が必要で、標準3DGS viewerとの互換性は得られません。

### B. GSORB本体の`SavePly()`を標準schemaへ変更

最も根本的ですがGSORB coreの修正・再ビルドが必要です。また、GSORBの直接RGB表現を正しいSH係数へ変換する必要があり、属性名のみの変更では不十分です。現在の作業制約と既存GSORB PLY利用への影響を考え、初手としては採用しません。

### C. wrapper側で標準PLYへ変換（採用）

GSORBの本体・元ファイルを保ち、ROS wrapperのみを変更できます。既存viewerへ渡すための互換出力を追加できます。必要なビルドは`gsorb_ros2`のcolcon buildです。`build.sh`は実行しません。

## 5. 動作確認

2026-11-06に現在のPLYを変換し、147,625 Gaussianを`GaussianModel_3dgs.ply`へ出力した。元PLYは保持されている。

既存PLYの手動変換:

```bash
cd ~/colcon_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run gsorb_ros2 gsorb_ply_to_3dgs.py \\
  --input ~/colcon_ws/src/gsorb_ros2/config/GaussianModel.ply
```

生成PLYのheader、vertex数、DC/高次SH/形状属性を確認した。RVizSplatのPLY readerで147,625点すべてを読め、有限のDC coefficientsとgeometry propertiesがあることを確認した。専用`gsorb_ply_viewer.rviz`を追加し、RVizSplatで147,625 splatsがロードされ、CUDA sort/renderのログが出ることを確認した。RViz2ウィンドウはユーザーが確認できるよう起動したまま。

ユーザーが使ったbrowser viewerは未特定のため、そこでの最終確認は未実施。viewer固有の追加propertyが要求された場合は、viewer名/URLとエラーを確認する。

調査では3DGS標準schemaとワークスペース内RVizSplat parserを基準にし、degree 3のproperty setを出力する。実browser viewerで読み込めない場合はviewer名/URLとエラーを確認して固有schemaへ対応する。ゼロの`f_rest_*`はparser互換のためであり、方向依存色を復元するものではない。

## 6. ビルド制約

- GSORB本体および他パッケージの`build.sh`は実行しない。必要であれば利用者へ実行対象と理由を案内する。
- wrapper変換処理を実装した後のビルドは次の対象限定colconコマンドとする。

  ```bash
  cd ~/colcon_ws
  source /opt/ros/humble/setup.bash
  colcon build --packages-select gsorb_ros2 --parallel-workers 1
  source install/setup.bash
  ```

## 7. 完了状況

- [x] 元PLYを保持した互換PLY変換器とStereo shutdown時の自動変換を実装する。
- [x] 既存PLY 147,625点を`GaussianModel_3dgs.ply`へ変換する。
- [x] `colcon build --packages-select gsorb_ros2 --parallel-workers 1`が成功する。
- [x] RVizSplatで互換PLYをロードし、147,625 splatsの描画処理が動く。
- [ ] Stereoノードshutdown時の自動変換を次の実データ終了時に確認する。
- [ ] 対象browser viewerで読み込む（viewer未特定）。
- [x] GSORBが高次SHを持たないため`f_rest_*`は0であると記録する。
- [x] `build.sh`をこちらの判断で実行していない。
