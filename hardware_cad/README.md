# Hardware CAD / 3Dプリント運用ルール

## 基本制約
- **設計・会話・図面基準単位**: `mm`
- **対象3Dプリンタ**: Bambu Lab A1 mini
  - 造形サイズ: `180 × 180 × 180 mm`
  - ノズル径: `0.4 mm`（嵌合・クリアランス公差を設計時に考慮すること）

## ディレクトリ構成
- `solidworks/`: SolidWorks（Parallels / Win11）の元データ（`.SLDPRT`, `.SLDASM` 等）
- `exports/`: 3D プリント・レビュー用の書き出しデータ（`.STL`, `.STEP`, `.3MF` 等）

## Blender 連携時の単位ルール
- Blender 内部は `1 unit = 1 m` 換算で扱うこと（例: `50 mm` → `0.05 unit`）。
- 3D プリント用 STL を書き出す際は、**スケール係数 `1000`** を明記して `mm` 寸法へ戻すこと。
- 書き出しファイル名に版数・用途・（必要に応じ係数）を残すこと。

## 座標系メモ
- マウント設計時は、[docs/02_specs.md](../docs/02_specs.md) のボディ座標系 (B)（`+X_B` 指先方向、`+Z_B` 手背外向き法線）と WT9011DCL の基板印字軸の関係を必ず記録し、`config/default.yaml` の `sensor.pcb_to_body_rotation` に反映する。
