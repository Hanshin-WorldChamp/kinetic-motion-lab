# Kinetic Motion Lab

身体動作・スポーツモーション（MVP: シャドーピッチの手先並進速度・指先相当点の速さ・フォーム指標・再現性解析）を計測・解析するプロジェクトです。

## クイックスタート

### 1. ブラウザ完結型 Web アプリ（PWA / Web Bluetooth 推奨）
Python やターミナル起動なしで、**macOS Chrome/Edge・Android Chrome・iPad Bluefy** から WT901BLE67 に直接 BLE 接続できます。

```zsh
cd frontend
npm install
npm run dev
# → 表示された URL（例: http://localhost:5173）を Chrome/Edge で開く
```

本番ビルド（静的配信・GitHub Pages / Vercel / Cloudflare Pages / 将来の Capacitor アプリ化対応）:
```zsh
cd frontend
npm run build    # frontend/dist/ を生成（base: "./" 相対パス）
npm test         # TypeScript 単体テスト＋Python 実機ログとのクロス検証
```

#### 対応デバイス別の使い方
- **macOS (M4 MacBook Air) / Android スマホ（Pixel 8 等）**: Chrome または Edge で HTTPS（GitHub Pages URL または `localhost`）から開き、`BLE DIRECT` → `CONNECT BLE` をクリック。初回はセンサーを水平（`+Z` 上向き）に置いて **⚙ 設定 → `1-TAP FLAT CALIBRATE (1s)`** を実行してください（既定オフセットは `[0, 0, 0]`）。
- **iPad / iPhone**: 標準 Safari は Web Bluetooth 非対応のため、無料アプリ **Bluefy** で同じ HTTPS URL を開く（Bluefy 内ブラウジング前提のため、ホーム画面 PWA / Service Worker のオフライン動作は対象外）。将来の App Store / ネイティブ配布時は、`frontend/src/sensors/bleTransport.ts` の `BleTransport` 実装を `@capacitor-community/bluetooth-le` アダプタに差し替えて Capacitor 化します。
- **GitHub Pages 自動デプロイ**: `main` ブランチへ push すると `.github/workflows/deploy-pages.yml`（Node 24: `npm ci && npm test && npm run build`）が `frontend/dist/` を自動公開します。GitHub リポジトリの **Settings → Pages → Build and deployment → Source: `GitHub Actions`** を有効にしてください。
  - ※ HTTPS 公開ページからの `LOCAL WS`（`ws://127.0.0.1:8765`）接続は、ブラウザの Mixed Content 制限を受ける場合があります（ローカル WS 併用時は `http://localhost:5173` から開いてください）。
- **WT9011DCL 運用モード**: `±16 g` / `±2000 deg/s` は全力投球で飽和するため、既定は **Relative / Practice モード**（飽和時も `CLIPPED (REF)` バッジ付きで相対スコア・アームアングル・再現性 `SD` を表示）。将来の高レンジ自作基板（`hardware_eda/`）移行後は、設定画面から **Strict Mode**（飽和破棄）へ切り替えます。

### 2. Python バックエンド（ローカル WS 配信・検証・テスト）
```zsh
python3 -m venv .venv
source .venv/bin/activate
pip install -r backend/requirements.txt

# 実機 BLE 配信（ws://127.0.0.1:8765 — Web アプリの LOCAL WS モードで接続）
python3 -m backend.server

# オフラインリプレイ配信
python3 -m backend.server --replay data/raw/sat_wrist.jsonl --speed 1.0

# テスト実行
.venv/bin/pytest -v tests/test_frame.py
```

個体固有の加速度オフセットや macOS CoreBluetooth UUID ヒントは、Git 管理外の `config/local.yaml` に記載します（下は形式例）。
```yaml
# config/local.yaml
sensor:
  acc_offset_m_s2: [0.0, 0.0, 0.0] # 実測した個体オフセット値 [m/s^2] を設定
  ble:
    device_uuid: "<YOUR-MAC-COREBLUETOOTH-UUID>"
```

## ディレクトリ構成

| パス | 役割 |
|---|---|
| `GEMINI.md` | プロジェクトルール・単位系・制約・正本分担の定義 |
| `AGENTS.md` | AI エージェント共通の参照ルール |
| `docs/01_requirements.md` | 機能・非機能要件定義書 |
| `docs/02_specs.md` | 共通 IMU サンプル契約・数理モデル・WebSocket JSON 仕様書 |
| `docs/03_roadmap.md` | 開発フェーズ計画・完了条件（DoD） |
| `docs/sensors/wt9011dcl.md` | WT9011DCL 固有の BLE 通信・パケット・基板軸写像仕様 |
| `config/default.yaml` | センサー設定・ODR・ギャップ許容・静止閾値・物理パラメータ（既定値） |
| `backend/sensors/` | ハードウェア抽象インターフェース（`base.py`）および各種センサー実装 |
| `backend/kinematics.py` | ハードウェア非依存の物理演算・イベント切り出し・解析エンジン（SI 単位） |
| `backend/server.py` | WebSocket 配信サーバー（SI → UI 表示単位変換境界、`--replay` 同梱） |
| `frontend/` | **Vite + TypeScript + Web Bluetooth PWA**（`BLE DIRECT` / `LOCAL WS` / `JSONL` 再生・1 タップ静止校正・CSV 出力・Capacitor 対応 `BleTransport` 抽象層） |
| `frontend/tests/` | TypeScript 単体テスト・Python 実装とのクロス検証（`node --test`） |
| `tests/` | Python 数値検証・単体テスト・実機ログ回帰テスト（`pytest`） |
| `data/raw/` | 実機計測の生ログ置き場（Git 管理外） |
| `data/samples/` | 検証用サンプルデータ置き場 |
| `hardware_cad/` | 3D プリント筐体・マウント CAD データと書き出しルール |
| `hardware_eda/` | 将来の自作基板・最適センサー移行先（KiCad 予定、`±32 g` 以上 / `±4000 deg/s` 以上要件） |
