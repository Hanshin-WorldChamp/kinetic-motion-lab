# Kinetic Motion Lab — プロジェクトルール

## 1. プロジェクト概要
身体動作・スポーツモーション（MVP: シャドーピッチの手先速度・指先相当点の速さ・フォーム解析）を計測・解析するシステム。
現在のプロトタイプでは手軽な **WT9011DCL** (BLE 9軸IMU) を使用するが、将来的には最適なセンサーモジュールの選定および自作回路（`hardware_eda/`）への移行を前提とし、ハードウェア非依存のアーキテクチャを維持する。

## 2. ドキュメントの正本（Single Source of Truth）
- `GEMINI.md`: プロジェクトルール・アーキテクチャ制約・単位系・開発方針・ドキュメント役割分担の正本
- `docs/01_requirements.md`: 機能・非機能要件の正本
- `docs/02_specs.md`: 共通 IMU サンプル契約・数理モデル・WebSocket JSON スキーマの正本
- `docs/sensors/wt9011dcl.md`: WT9011DCL 固有の BLE 通信プロトコル・レジスタ・基板軸写像の正本
- `docs/03_roadmap.md`: 開発フェーズ計画・完了条件（DoD）の正本

## 3. センサー抽象化ルール
- `backend/sensors/base.py` は通信方式（BLE / UART / UDP 等）に依存しない共通サンプル供給インターフェース（`ImuSample` / `SampleFlags` / `SensorCapabilities` / `SensorSource` / `SensorDisconnected`）のみを定義する。
- `SensorSource` は非同期イテレータ（`stream()`）と明示的ライフサイクル・能力情報（`SensorCapabilities`）を提供し、欠落数（`gap_samples`）の推定とデータ品質フラグ付与はドライバー層のみの責務とする（解析層で再推定しない）。
- 各センサードライバー（例: `backend/sensors/wt9011dcl.py`）が通信・パケット解析・生値スケール変換・基板軸→ボディ軸写像を吸収し、SI 単位の `ImuSample` へ変換して解析層へ渡す。
- 解析エンジン（`backend/kinematics.py`）や UI（`frontend/`）には、特定センサーの型番・プロトコル固有のロジック（`0x55` パケット等）・基板印字軸を持ち込まない。

## 4. 開発環境・ツール役割分担
- **PC**: M4 MacBook Air (24 GB RAM, macOS)
- **3Dプリンタ**: Bambu Lab A1 mini (180×180×180 mm, 0.4 mmノズル)
- **CAD**: SolidWorks (Parallels/Win11), Blender (1 unit = 1 m換算)
- **AIエージェント**:
  - **Antigravity (Google AI Pro)**: 全体設計、`docs/` 更新、数理モデル・UI仕様レビュー
  - **Muse Code (Everyday usage)**: `backend/` および `frontend/` の実装・リファクタリング・テスト
  - **旧Cursor (無料枠)**: コード閲覧、デバッグ、ターミナル実行

## 5. 単位・座標系・出力ルール
- **会話・CAD図面・3Dプリント**: `mm` 基準（Bambu Lab A1 mini: 180×180×180 mm、0.4 mm ノズル公差を考慮。Blender 入力時は `1 unit = 1 m` 換算、書き出し時は 1000 倍係数を明記）。
- **物理演算内部 (`backend/kinematics.py`)**: SI 単位系（`m`, `s`, `m/s`, `m/s^2`, `rad/s`, 単位クォータニオン `[w, x, y, z]`）。
- **UI 表示**: 速度は `km/h`（必要に応じ `m/s` 併記）、角速度は `deg/s` および `rps`/`rpm`、加速度波形は `g`。SI → 表示単位の変換は WebSocket シリアライズ境界のみで行う。
- **座標系**: ハードウェア非依存の **ボディ座標系 (B)**（右手系: `+X_B` 指先方向、`+Z_B` 手背外向き法線、`+Y_B = Z_B × X_B` 右手親指側）から **世界座標系 (W)**（右手系・`+Z_W` 鉛直上向き）への回転 $R(q)$ を用いる。基板印字軸からボディ座標系への写像は各センサードライバー層の責務とする。

## 6. 開発方針・ガードレール
- 公式アプリ経由の CSV 出力に依存せず、Python (`bleak`) で BLE 直接受信・リアルタイム処理を行う。
- 積分ドリフト対策として、**静止区間検知によるバイアス推定・姿勢整合・速度リセット（ZUPT）** および **投球イベント切り出し** を必須とする（投球区間途中での ZUPT は禁止）。
- 積分時間刻みは設定 ODR 基準の固定値 $\Delta t = 1/\text{ODR}$ とし、ホスト時刻は欠落（ギャップ）検出および実効 Hz 計測に用いる。実効 Hz が設定 ODR から許容範囲外へ乖離した場合・パケット欠落超過・センサー飽和（クリッピング）・姿勢異常時は当該試行を破棄する。
- UUID・ODR・物理パラメータ・閾値は `config/default.yaml`（個人環境の上書きは `.gitignore` 対象の `config/local.yaml`）で管理し、`.env` には環境設定・秘匿情報のみを置く。
- 大規模な実装変更および API / WebSocket JSON スキーマ変更の前には、必ず `docs/02_specs.md` を先に更新し、`schema_version` と `backend/`・`frontend/` の整合性を保つ。
