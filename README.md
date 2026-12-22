# NWayBlenderMaya

N-Way shape blending deformer (`nwayBlender`) and generalized barycentric coordinate controller (`weightController`) for Autodesk Maya (2014–2027).

<p align="center">
  <img src="docs/NWayBlender.jpg" alt="NWayBlenderMaya" width="620">
</p>

## Installation & Usage / 導入と使い方

1. Download [**`NWayBlenderMaya-all-platforms.zip`**](https://github.com/shizuo-kaji/NWayBlenderMaya/releases/latest/download/NWayBlenderMaya-all-platforms.zip) from [GitHub Releases](https://github.com/shizuo-kaji/NWayBlenderMaya/releases/latest).
   - GitHub Actions CI builds binaries for **Windows (`.mll`, Maya 2018–2027)**, **macOS (`.bundle`, Maya 2019–2027; Universal `x86_64` + `arm64` for 2024+)**, and **Linux (`.so`, Maya 2018–2027)**.
   - Linux prebuilt `.so` binaries target EL8+ (glibc 2.28+, e.g., Rocky/RHEL 8/9, Ubuntu 20.04+); on older EL7 systems, build from source with `build.py`.
2. Extract the ZIP and drag and drop `install.mel` into the Maya viewport.
   - On Windows, extract to an ASCII-only folder path (spaces are supported, e.g. `C:/MayaPlugins/...`; Maya's module and Python plugin loaders on Windows do not load from paths containing non-ASCII characters).
   - Registers Maya versions (`2014`–`2027`) in a single `.mod` file, clears macOS Gatekeeper quarantine (`com.apple.quarantine`), adds an **NWay** button to the `KajiDeformers` shelf, and launches the unified bilingual (EN / 日本語) UI.
3. Select source blend meshes (same or different vertex counts / topologies), Shift-select the target (base) mesh last, and click **Create nwayBlender**.
4. Optionally create a **WeightController** from polygon handle transforms + a controller transform and connect it to the deformer.
   - Interactive sample scenes (`examples/*.ma`, including both WeightController and cross-topology auto-correspondence demos) can be opened from the **Samples** menu in the UI — drag the `Weight_Controller` handle on the pad to blend interactively.
- **Updating**: Extract the new Release ZIP (into a separate folder on Windows to avoid locked `.mll` files) and drag and drop the new `install.mel` into Maya. This updates the `.mod` path, shelf button, and UI (if the old plugin is in use in the current scene, restart Maya once). Alternatively, close Maya and overwrite the existing folder.

### Arbitrary-Mesh Correspondence (Auto / Semi-Auto)

`nwayBlender` automatically registers arbitrary blend meshes onto the base mesh topology while keeping compatibility with identical-topology scenes:

- **Full-Auto Modes** (`correspondenceMode`):
  - `auto` (default): exact 1:1 index fast path when vertex counts match and no landmarks are given; otherwise **Non-Rigid ARAP ICP**.
  - `nonRigidICP`: scale-invariant, stiffness-annealed ARAP Non-Rigid ICP with reverse coverage pull and open-boundary protection.
  - `closestPoint`: fast two-sided BVH closest-point projection with light ARAP fairing.
  - `uvSpace`: seam-safe 2D UV-space triangle BVH correspondence (falls back to `nonRigidICP` if UVs are missing).
  - `exactIndex`: strict legacy 1:1 vertex index matching.
- **Pre-Alignment** (`preAlignMode`): `none`, `centroid` (default, area-weighted), `centroid+scale`, `rigidICP` (proper-rotation SO(3) PCA + trimmed Umeyama ICP), and `similarityICP`. Enable `keepTargetPose` to preserve and blend the source mesh's scale/rotation/offset.
- **Live Surface Tracking** (`liveSurfaceTracking`): caches fold-safe barycentric bindings with local orthonormal offset frames so animated source meshes update in O(N) without re-running ICP.
- **Semi-Auto Landmarks & Inspection** (`scripts/ui_nwayBlender.py`):
  - **+LM (Sel)**: pair selected vertices on base and source meshes (`baseVtx:targetVtx`).
  - **Suggest LM**: generate farthest-point-sampled, surface-constrained locator pairs (`geometryConstraint`).
  - **Apply LM**: convert adjusted locators into barycentric landmark tokens (`baseVtx:TtriIdx:u:v`) and recompute correspondence.
  - **Bake Reg**: create an editable copy of the base mesh with `registeredPoints[idx]` for inspection or sculpting.

### 日本語
1. [GitHub Releases](https://github.com/shizuo-kaji/NWayBlenderMaya/releases/latest) から [**`NWayBlenderMaya-all-platforms.zip`**](https://github.com/shizuo-kaji/NWayBlenderMaya/releases/latest/download/NWayBlenderMaya-all-platforms.zip) をダウンロードします（GitHub Actions CI が Windows `.mll` / macOS `.bundle` [2024+ Universal] / Linux `.so` をビルドして同梱）。
   - Linux 版バイナリ（`.so`）は EL8 以降（glibc 2.28+）を対象としています（EL7 環境では `build.py` でソースビルドしてください）。
2. ZIP を展開し、`install.mel` を Maya のビューポートにドラッグ＆ドロップするとモジュールが登録されます（macOS の検疫属性も解除されます）。
   - Windows では非 ASCII 文字（日本語フォルダ名など）を含まないパスへ展開してください（スペースは可。例: `C:/MayaPlugins/...`）。
3. ブレンド元メッシュ（同一トポロジ・異トポロジどちらも可）→ 対象（ベース）メッシュの順に選択し、「nwayBlender を作成」を押します。WeightController の作成・接続も同じ UI から行えます。
4. **異トポロジ対応（自動／半自動）**: 頂点数が異なる場合は既定の `auto` で非剛体 ARAP ICP を自動実行し、`uvSpace` / `closestPoint` も選択できます。「LM提案」→ターゲットロケーター調整→「LM適用」や「登録メッシュ作成」にも対応しています。
   - インタラクティブなサンプルシーン（`examples/*.ma`: WeightController デモ・異トポロジ自動対応デモ）は UI の **サンプル** メニューから開けます。`Weight_Controller` ハンドルをパッド上で動かすとリアルタイムにブレンドされます。
- **アップデート方法**: 新しい Release ZIP を展開し（Windows で Maya 起動中は `.mll` ロック回避のため別フォルダへの展開を推奨）、新しい `install.mel` をドラッグ＆ドロップすると `.mod` の参照先・シェルフ・UI が更新されます（現在のシーンで旧ノードを使用中の場合のみ Maya を再起動してください。Maya 終了中なら既存フォルダの上書き展開でも更新できます）。

## Directory Structure

```text
├── include/           # Shared C++ headers + correspondence.h
├── src/               # Plugin sources (nwayBlender, weightController)
├── scripts/           # PyMEL-free bilingual UIs (ui_nwayBlender.py, ui_weightController.py)
├── plug-ins/<version>/ # Populated by GitHub Releases ZIP (or local build.py); repo stays binary-free
├── icons/             # Shelf icon (nwayBlender.svg)
├── examples/          # Interactive sample scenes (.ma, Weight_Controller pad, Maya 2018–2027)
├── docs/              # Demo image & movie (NWayBlender.jpg, NwayMaya.mov)
├── CMakeLists.txt     # Cross-platform CMake build (Maya 2016–2027)
├── build.py           # Out-of-tree builder
└── install.mel        # Drag-and-drop Maya module installer
```

## Building from Source / ソースからのビルド

```bash
python -X utf8 build.py --maya 2027
```

## Legacy Usage / 従来の起動方法

Existing scenes and scripts remain compatible (`nwayBlender` `0x00000300`, `weightController` `0x00000400`):

```python
import ui_nwayBlender as ui
ui.UI_NwayBlender()
import ui_weightController
ui_weightController.UI_WeightController()
```

## References

- S. Kaji, *Tetrisation of Triangular Meshes and Its Application in Shape Blending*, Mathematical Progress in Expressive Image Synthesis III, Springer, pp. 7–19, 2016. doi:[10.1007/978-981-10-1076-7_2](https://doi.org/10.1007/978-981-10-1076-7_2)
- K. Hormann and M. S. Floater, *Mean value coordinates for arbitrary planar polygons*, ACM TOG, 2006.

## License

MIT License.
