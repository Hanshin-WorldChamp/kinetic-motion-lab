# 開発計画・マイルストーン

## Phase 1: 疎通確認 & リポジトリ基盤（目標: 1〜2日）
- [x] ディレクトリ基盤・`GEMINI.md` / `AGENTS.md` / `docs/` / `config/default.yaml` / `.gitignore` 配置
- [x] Cursor 設計レビューおよび Muse Code 技術検証の反映（`GEMINI.md`, `docs/02_specs.md`, `docs/sensors/wt9011dcl.md`, `docs/03_roadmap.md`）
- [x] `backend/sensors/wt9011_discover.py`（`base.py` 非依存、GATT 一覧・生パケットログ保存＆オフライン再生対応・60 秒通知回数/実効 Hz 計測・レンジ/オフセット切り分け・2 パターン飽和テスト）を実行し、実機結果を `docs/sensors/wt9011dcl.md` §5 に記録
- [x] 実機結果（`0x61` 20B×4、`0x59` 無効、`±16 g` 確定）を踏まえて `backend/sensors/base.py`（`ImuSample` / `SampleFlags` / `SensorCapabilities` / `SensorStats` / `SensorSource` / `SensorDisconnected`）を確定・実装
- [x] `backend/sensors/wt9011dcl.py`（`base.py` 実装）を実装し、実機での静止面検証を完了（`99.34 Hz` / `drops=0`、全 3 軸・5 面確認済み）

### Phase 1 完了条件（DoD: Definition of Done）
以下をすべて満たし、[docs/sensors/wt9011dcl.md](sensors/wt9011dcl.md) §5 の実機検証記録を埋めた時点で Phase 1 完了とする。

1. **[完了]** Service / Notify / Write UUID（および標準 Battery Service 非搭載）を実機特定して記録している（`WT901BLE67`, `5f9a34fb` 系）。**UUID 未特定の場合は Phase 1 未完了とし、推測値での先行実装は行わない。**
2. **[完了]** 受信パケット種別（`0x61` 20B×4 バッチ単一モード）・チェックサムなし・加速度レンジ（`±16 g`, `2048 counts/g`）・PCB 固定オフセット概算・`0x59` デフォルト無効を特定済み。
3. **[完了（AHRS 方針確定）]** `0x59` がデフォルト無効のため、MVP はドライバー内 6-DOF Madgwick AHRS（`quat_source="ahrs"`、正規化ノルム `1.0` 保証）への切替方針を確定・記録済み。
4. **[完了]** 静止面検証（`+Z`, `-Z`, `-X`, `+Y`, `+X` の 5 面・全 3 軸）で符号規約および $\vec{a}_{\text{lin},W} \approx \vec{0}$ を実機 `wt9011dcl.py` で確認済み（水平成分 `0.00 m/s^2`、鉛直誤差 `-0.12`〜`+0.19 m/s^2`。`-Y` 面は任意確認可）。
5. **[完了]** 60 秒連続計測（`59.97 s` / 1490 通知 `24.85 notify/s` / 5960 サンプル `99.38 Hz` / バッチ通知判定で推定欠落 `0`）および生パケットログ保存（`data/raw/stationary_60s.jsonl`）を完了。
6. **[完了]** **手首位置**（`sat_wrist.jsonl`: acc `15.28 g`, gyro 飽和 `3` フレーム）と**ボール握持位置**（`sat_ball.jsonl`: acc `15.96 g`, gyro 飽和 `12` フレーム）の 2 パターン飽和比較を記録済み。
7. **[完了]** `backend/sensors/wt9011dcl.py` が `backend/sensors/base.py` の契約のみで動作（実機 `99.34 Hz` / `drops=0`）し、ハードウェア固有処理が `backend/sensors/` 外へ漏れていない。

> ※ 切断→再接続の反復耐久テストは Phase 3 以降のスコープとする。

## Phase 2: デバイス側プロトタイプ（並行作業）
- [ ] Phase 1 の 2 パターン飽和テスト結果をもとに装着方式を決定する（**MVP は飽和の少ない「手首/手の甲マウント」を第一候補**とし、飛散防止ストラップ付きボール型は高レンジ自作基板フェーズ `hardware_eda/` で本命検討）。WT9011DCL の実寸計測（ノギス等）とボディ座標系 `+X_B` / `+Z_B` の物理向きを確定
- [ ] 選定方式に応じて `config/default.yaml` の `sensor.pcb_to_body_rotation` および `kinematics.r_hand_m`（ボール型の場合は `[0.0, 0.0, 0.0]`）を更新
- [ ] SolidWorks（`hardware_cad/solidworks/`）でマウント形状モデリング → Bambu Lab A1 mini（180×180×180 mm, 0.4 mm ノズル）でテスト出力・フィット確認

## Phase 3: シャドーピッチ解析エンジン (`backend/`)
- [x] `backend/kinematics.py`: 座標変換・重力除去・静止検知（ロール/ピッチ整合→バイアス再推定→ZUPT）・投球イベント切り出し（1球自動検出）・破棄条件（`packet_gap` / `rate_mismatch` / `saturated` / `quat_invalid`）実装
- [x] 手先並進速度・指先相当点の速さ（同一リリース時刻 $t_r$ のベクトル合成）・フォーム指標（最大角速度・`atan2` アームアングル・`release_vector_world`）の算出
- [x] `tests/test_frame.py`: 静止 6 面で $\vec{a}_{\text{lin}} \approx 0$、既知の $\vec{\omega} \times \vec{r}$ 数値テスト、二重軸変換防止テスト、ZUPT/破棄条件/WS スキーマ/実機ログ回帰テスト（9/9 passed）
- [x] `backend/server.py`: WebSocket（`schema_version: 1`, `status` / `pitch_result`）で解析結果をリアルタイム配信（`--replay` リプレイモード同梱。`.venv` への `websockets` 導入後すぐに起動可能）

## Phase 4: 解析UI (`frontend/`) & キャリブレーション
- [x] ブラウザ完結型 Web アプリ構築（`frontend/` Vite + TypeScript + PWA: Web Bluetooth 直結 / Local WS / JSONL 再生、OLED 高コントラスト UI、再現性 `SD`・1 タップ静止校正・装着向きプリセット・CSV 出力、将来 Capacitor ネイティブ化向け `BleTransport` 分離）
- [x] 飽和検知改善（オフセット減算後 `ACC_CLIPPED` 判定、`quality` フィールド追加）・トリガー閾値調整（`45.0 m/s^2` / `14.0 rad/s`）
- [ ] 実機フォーム計測での `r_hand_m`・静止閾値（`zupt.*`）・リリース時刻 $t_r$ のさらなる検証
- [ ] （拡張）高レンジ IMU 自作基板（`hardware_eda/`）移行後の絶対球速照合・Strict モード運用、Capacitor ネイティブ化（iPad / Android）、3D 簡易ベクトル可視化、ゴルフスイング/バッティング用解析モード追加
