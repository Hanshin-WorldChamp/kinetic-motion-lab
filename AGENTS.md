# AGENTS.md

プロジェクトルール・制約・ドキュメントの役割分担は、**`GEMINI.md`** を正本（Single Source of Truth）として参照すること。

## エージェント共通ルール
1. コード変更前に `GEMINI.md` と `docs/02_specs.md`（センサー変更時は `docs/sensors/<model>.md` も）を確認すること。
2. 物理演算・座標変換を変更する際は、SI 単位系・座標系規約（B→W）・静止時バイアス推定/ZUPT・欠落破棄ポリシーを壊さないこと。
3. CAD / 3D プリント筐体に関する作業は `GEMINI.md` の制約および `hardware_cad/README.md` に従うこと。
4. API / WebSocket の JSON スキーマを変更する場合は `docs/02_specs.md` を先に更新し、`schema_version` と `backend/`・`frontend/` の整合性を同時に取ること。
