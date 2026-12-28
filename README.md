# PoissonMLS

Moving Least Squares and Poisson mesh deformer (`PoissonMLS`) for Autodesk Maya (2014–2027).

Handles 1, 2, 3, or coplanar control points cleanly via nullspace-preserving pseudo-inverse regularization, and tracks parented control points in true world space via `decomposeMatrix`.

<p align="center">
  <img src="docs/soldier-rest.jpg" alt="Soldier rest" width="48%">
  <img src="docs/soldier-deformed.jpg" alt="Soldier deformed" width="48%">
</p>

> **Related interactive browser demos:** Try related mesh deformation, Lie-theoretic affine blending, and ARAP methods in the browser (no Maya required):
> [pose-studio](https://shizuo-kaji.github.io/pose-studio/) (mesh deformation, pose interpolation, point-cloud blending), [liemorph](https://shizuo-kaji.github.io/liemorph/) (2D ARAP deformation and shape interpolation), and [AffineLib](https://shizuo-kaji.github.io/AffineLib/) (3D affine blending).

## Installation & Usage / 導入と使い方

1. Download [**`PoissonMLS-all-platforms.zip`**](https://github.com/shizuo-kaji/PoissonMLS/releases/latest/download/PoissonMLS-all-platforms.zip) from [GitHub Releases](https://github.com/shizuo-kaji/PoissonMLS/releases/latest).
   - GitHub Actions CI builds binaries for **Windows (`.mll`, Maya 2018–2027)**, **macOS (`.bundle`, Maya 2019–2027; Universal `x86_64` + `arm64` for 2024+)**, and **Linux (`.so`, Maya 2018–2027)**.
   - Linux prebuilt `.so` binaries target EL8+ (glibc 2.28+, e.g., Rocky/RHEL 8/9, Ubuntu 20.04+); on older EL7 systems, build from source with `build.py`.
2. Extract the ZIP and drag and drop `install.mel` into the Maya viewport.
   - On Windows, extract to an ASCII-only folder path (spaces are supported, e.g. `C:/MayaPlugins/...`; Maya's module and Python plugin loaders on Windows do not load from paths containing non-ASCII characters).
3. Select one or more control transforms, Shift-select the target mesh last, and click **Create PoissonMLS**.
   - Sample scene (`examples/PoissonMLS_sample.ma`) can be opened from the **Samples** menu in the UI.
- **Updating**: Extract the new Release ZIP (into a separate folder on Windows to avoid locked `.mll` files) and drag and drop the new `install.mel` into Maya. This updates the `.mod` path, shelf button, and UI (if the old plugin is in use in the current scene, restart Maya once). Alternatively, close Maya and overwrite the existing folder.

### 日本語
1. [GitHub Releases](https://github.com/shizuo-kaji/PoissonMLS/releases/latest) から [**`PoissonMLS-all-platforms.zip`**](https://github.com/shizuo-kaji/PoissonMLS/releases/latest/download/PoissonMLS-all-platforms.zip) をダウンロードします（GitHub Actions CI が Windows `.mll` / macOS `.bundle` [2024+ Universal] / Linux `.so` をビルドして同梱）。
   - Linux 版バイナリ（`.so`）は EL8 以降（glibc 2.28+）を対象としています（EL7 環境では `build.py` でソースビルドしてください）。
2. ZIP を展開し、`install.mel` を Maya のビューポートにドラッグ＆ドロップするとモジュールが登録されます（macOS の検疫属性も解除されます）。
   - Windows では非 ASCII 文字（日本語フォルダ名など）を含まないパスへ展開してください（スペースは可。例: `C:/MayaPlugins/...`）。
3. 制御点（1個〜・同一平面上も可）→ 対象メッシュの順に選択して「PoissonMLS を作成」を押します。
   - サンプルシーン（`examples/PoissonMLS_sample.ma`）は UI の **サンプル** メニューから開けます。
- **アップデート方法**: 新しい Release ZIP を展開し（Windows で Maya 起動中は `.mll` ロック回避のため別フォルダへの展開を推奨）、新しい `install.mel` をドラッグ＆ドロップすると `.mod` の参照先・シェルフ・UI が更新されます（現在のシーンで旧ノードを使用中の場合のみ Maya を再起動してください。Maya 終了中なら既存フォルダの上書き展開でも更新できます）。

## Directory Structure

```text
├── include/           # Shared C++ headers (AffineLib, MeshMaya, tetrise, laplacian, distance, ...)
├── src/               # Plugin source (PoissonMLS.h, PoissonMLS.cpp)
├── scripts/           # PyMEL-free bilingual UI (ui_PoissonMLS.py)
├── plug-ins/<version>/ # Populated by GitHub Releases ZIP (or local build.py); repo stays binary-free
├── icons/             # Shelf icon (PoissonMLS.svg)
├── examples/          # Sample scene (.ma, Maya 2018–2027)
├── docs/              # Example images and demo video
├── CMakeLists.txt     # Cross-platform CMake build (Maya 2016–2027)
├── build.py           # Out-of-tree builder
└── install.mel        # Drag-and-drop Maya module installer
```

## Building from Source / ソースからのビルド

```bash
python -X utf8 build.py --maya 2027
```

## Legacy Usage / 従来の起動方法

Existing scenes and scripts remain compatible (`PoissonMLS` `0x00000333`):

```python
import ui_PoissonMLS as ui
ui.UI_PoissonMLS()
```

## References

- S. Kaji and H. Ochiai, *A Concise Parametrization of Affine Transformation*, SIAM Journal on Imaging Sciences, Vol. 9, Issue 3, pp. 1355–1373, 2016. doi:[10.1137/16M1056936](https://doi.org/10.1137/16M1056936)
- S. Schaefer, T. McPhail, and J. Warren, *Image deformation using moving least squares*, ACM TOG, 2006.

## License

MIT License.
