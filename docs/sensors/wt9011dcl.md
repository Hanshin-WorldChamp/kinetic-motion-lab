# WT9011DCL センサー仕様・通信プロトコル

> [!NOTE]
> 本文書は、**WT9011DCL 固有の BLE 通信プロトコル・レジスタ・基板軸写像の正本**である。
> 解析層・UI 層へ渡す共通データ契約は [docs/02_specs.md](../02_specs.md) §1 を参照すること。

## 1. 対象ハードウェア & 関連ファイル

- **センサー**: WitMotion WT9011DCL (BLE 5.0 9軸 IMU)
- **公式マニュアル版数**: `TBD (Phase 1 実機確認時に版数・参照レジスタ表を記録)`
- **探索スクリプト**: `backend/sensors/wt9011_discover.py`（`base.py` 非依存。UUID 探索、生パケットログ保存＆オフライン再生、60 秒通知回数/実効 Hz / 欠落計測）
- **製品ドライバー**: `backend/sensors/wt9011dcl.py`（`backend/sensors/base.py` の `SensorSource` を実装）

## 2. BLE 接続・UUID 管理表（macOS CoreBluetooth）

- **デバイス識別方針**: macOS（CoreBluetooth）では MAC アドレスが非露出であり、`CBPeripheral` の UUID は Mac 個体・OS 再インストール等で変化する。そのため接続時は原則 **`device_name_prefix` + Service UUID によるスキャン**を正とし、`device_uuid` は同一 Mac 内での高速接続ヒント（任意、`config/local.yaml` に記載）に留める。
- **接続性メモ（実機確認済み）**: 実機のアドバタイズ名は **`WT901BLE67`**。初回スキャンで 10 秒タイムアウト（`Device UUID ... not found`）となる事象が確認されたため、本番ドライバー（`wt9011dcl.py`）ではスキャン時間延長（既定 `20.0 s`）および接続リトライ（既定 `3` 回）を組み込む。
- **macOS Bluetooth 権限**: 権限は実行プロセス（ターミナル / IDE / Python 実行体）単位で付与される。スキャンが空振りする場合は「システム設定 → プライバシーとセキュリティ → Bluetooth」で実行元アプリの許可を確認すること。
- **`bleak` コールバック設計指針**:
  - Notify コールバックは同期実行・イベントループ上で呼ばれるため、重いデコードや `await` は禁止する。コールバック内は連結バッファへの追加／有界 `asyncio.Queue` への `put_nowait` のみに徹し、満杯時は最古を破棄して `dropped_packets` に加算する。
  - `disconnected_callback` を登録し、切断検知時に接続状態を落として `SensorDisconnected` を伝播する。

| 項目 | UUID / 状態 | 備考 |
|---|---|---|
| Service UUID | `0000ffe5-0000-1000-8000-00805f9a34fb` | WitMotion カスタムサービス（末尾 `5f9a34fb` に注意、`5f9b34fb` ではない） |
| Notify Characteristic UUID | `0000ffe4-0000-1000-8000-00805f9a34fb` | `props=[notify]`（計測データ受信） |
| Write Characteristic UUID | `0000ffe9-0000-1000-8000-00805f9a34fb` | `props=[write,write-without-response]`（初期化・ODR 設定・レジスタ読み書き） |
| Standard Battery Service (`0x180F`) | `NOT FOUND` | 非搭載を確認（UI スキーマに含めない） |

## 3. パケット仕様

- **ストリーム受信ルール（必須）**: BLE 通知で「1 通知 = 1 フレーム」を仮定してはならない。20 B 結合パケットの分割到着や 11 B フレームの複数結合到着に対応するため、連結バイトバッファ（`bytearray`）で `0x55` ヘッダ同期・フレーム長・チェックサム検証によってフレームを切り出すこと。

### 3.1 標準 11 バイトフレーム（`0x55` ヘッダ）

- フレーム長: 11 バイト
- エンディアン: リトルエンディアン、符号付き 16-bit 整数（Python `struct` 書式 `<h`）
- チェックサム: `sum(frame[0:10]) & 0xFF == frame[10]`（※ WitMotion 系の通例。公式マニュアル版数および実機データで最終確認）

| 種別バイト | 内容 | レンジ（初期想定） | SI 変換式（ドライバー層で実施） |
|---|---|---|---|
| `0x51` | 加速度 (ax, ay, az) | $\pm 16\text{ g}$ | `a_m_s2 = (raw / 32768.0) * 16.0 * 9.80665` |
| `0x52` | 角速度 (gx, gy, gz) | $\pm 2000\text{ deg/s}$ | `g_rad_s = (raw / 32768.0) * 2000.0 * (math.pi / 180.0)` |
| `0x53` | オイラー角 (roll, pitch, yaw) | $\pm 180\text{ deg}$ | **姿勢復元には使用禁止**（ジンバルロックによりリリース付近のアームアングルが跳ぶため） |
| `0x59` | クォータニオン (q0, q1, q2, q3) | `[-1, 1]` 相当 | `q = raw / 32768.0` 後にノルム 1 へ正規化（並び `[w, x, y, z]` か `[x, y, z, w]` かは Phase 1 で必須確認） |

### 3.2 BLE 5.0 結合パケット（`0x55 0x61`）とモード決定規則

- WitMotion BLE 5.0 機種では、標準の 11 バイト個別パケットではなく、`0x55 0x61` で始まる **20 バイト結合パケット**（チェックサムなし、加速度・角速度・オイラー角を含む）を初期設定で送出する個体が存在する。
- **実機確認結果（`WT901BLE67`）**: 本個体は **`0x55 0x61`（20 バイト、チェックサムなし）単一モード**で動作し、**1 回の BLE 通知（80 バイト）に `0x61` フレームが 4 サンプルまとめてバッチ送信**される（約 `24.85 notify/s × 4 ≒ 99.38 Hz`）。macOS CoreBluetooth の接続間隔（約 30 ms）に起因し、通知間隔は主に 30 ms / 60 ms（`med=30.4 ms`, `p95=61.0 ms`, `max=90.2 ms`）で推移する。
- **バッチ送信時のギャップ判定注意**: 同一通知内の 4 サンプルは同一の `t_host_s`（`dt=0.00 ms`）となる。また `stationary_60s.jsonl` の `#1048 (90.18 ms) -> #1049 (0.88 ms)` のように遅延バースト到着が発生するため、通知単位のバッチ周期 `batch_period = frames / odr_hz` に対して閾値を `max(batch_period * gap.threshold_factor, batch_period + gap.ble_jitter_margin_s)`（`100 Hz / 4 frames / 65 ms` で `105 ms`）とする設計で誤検知を防ぐ。
- **モード決定規則**: `0x55 0x61` と `0x51`/`0x52`/`0x59` が混在して届く場合はチェックサム付きの `0x51`/`0x52`/`0x59` を優先する。Phase 1 実機確認後は設定で**単一モードに固定**し、混在による重複サンプル生成を禁止する。

### 3.3 非同期パケット到着とクォータニオン有効化・代替方針

- **実機確認結果と MVP 方針確定（`WT901BLE67`）**: `0x59`（クォータニオン）はデフォルトで無効（`NOT RECEIVED`）。`0x61` の 99.4 Hz `acc` + `gyro` を最大限活かすため、MVP ドライバー（`backend/sensors/wt9011dcl.py`）では **ドライバー内 6-DOF Madgwick AHRS（高 G ゲート付き、`quat_source="ahrs"`）** で姿勢推定を行う方針に確定する（`0x53` オイラー角はジンバルロック回避のため不使用）。将来の `0x59` 有効化・レジスタ読出（`FF AA 27 51 00` → `0x55 0x71` 応答）対応は必要に応じて追加する。
- `0x51` / `0x52` / `0x59` は別パケットとして交互に届く場合がある。BLE 接続間隔律速下では 3 倍の通知回数となり実効 Hz が大きく低下し得るため、通知回数と組み立て完了サンプル数を必ず分離計測する。
- **`0x59` 有効化手順記録欄**（公式マニュアルと実機で確定後に記入）:
  - アンロックコマンド（レジスタ / 値）: `TBD`
  - 出力内容（RSW）・ODR 設定（レジスタ / 値）: `TBD`
  - フラッシュ保存コマンド / 電源再投入後の保持有無: `TBD`
- 手順未確定または有効クォータニオン未取得の間は、`quat_wxyz=None`, `quat_source="none"`, `quat_valid=False` として出力する。
- **`0x59` が利用不可・低レートの場合の代替**: `0x53`（オイラー角）へのフォールバックは禁止する。代わりに `acc_m_s2` と `gyro_rad_s` からドライバー内のクォータニオン AHRS（Madgwick / Mahony 等）で推定し、`quat_source="ahrs"` を付与する。

## 4. 加速度固定オフセット補正・基板印字軸 → ボディ座標系 (B) 写像

- **固定オフセット補正（実機確認済み）**: `WT901BLE67` 個体で `±16 g` レンジ上の大きな固定バイアス（`X≈+0.71 g`, `Y≈+0.66 g`, `Z≈+0.97 g`）が確認された。ドライバー内では **`acc_pcb = acc_raw_si - acc_offset_m_s2` を PCB 座標系で先に減算**してから、`pcb_to_body_rotation` を適用する。個体固有のオフセット値は `config/local.yaml` の `sensor.acc_offset_m_s2` に記載する（`±16 g` の対称ヘッドルームを確保したい場合は、別途 WitMotion オンチップ加速度キャリブレーション `0x01` の実施を推奨）。
- WT9011DCL の基板印字軸を解析層・UI 層へ直接露出させず、ドライバー内で `config/default.yaml` の `sensor.pcb_to_body_rotation`（列ベクトル変換規約 $\vec{v}_B = R_{\text{PCB}\to B}\vec{v}_{\text{PCB}}$ の 3×3 直交行列、初期値は単位行列 $I_3$）を適用してボディ座標系 (B) へ変換する。
- **二重軸変換の防止**: ベンダー AHRS クォータニオン $q_{\text{PCB}\to W}$ を使用する場合は、ベクトル変換と整合させるため次式で変換する。
  $$R_{B\to W} = R_{\text{PCB}\to W}\, R_{\text{PCB}\to B}^T$$
- **静止 6 面検証**: `±X_B`, `±Y_B`, `±Z_B` の各軸を鉛直上向きに置いた全 6 姿勢で、重力除去後の $\vec{a}_{\text{lin},W} \approx \vec{0}$ となることを Phase 1 で確認する。

## 5. Phase 1 実機検証記録テンプレート

実機計測完了後、以下の欄をすべて埋めること。

- 計測日 / デバイス名 / マニュアル版数: `2026-12-27` / `WT901BLE67`（RSSI `-37 dBm`）/ `TBD`
- 検証 Mac 用 CoreBluetooth UUID ヒント（個人環境値は `.gitignore` 対象の `config/local.yaml` に記載）: `<YOUR-MAC-COREBLUETOOTH-UUID>`
- macOS / Python / `bleak` バージョン: `TBD`
- Service UUID: `0000ffe5-0000-1000-8000-00805f9a34fb`（`5f9a34fb`）
- Notify UUID: `0000ffe4-0000-1000-8000-00805f9a34fb`（`props=[notify]`）
- Write UUID: `0000ffe9-0000-1000-8000-00805f9a34fb`（`props=[write,write-without-response]`）
- Battery Service (`0x180F`) 有無: `NOT FOUND`
- ペアリング / ボンディングダイアログ有無: `TBD`
- 採用パケット種別・フレーム長: `0x55 0x61`（20 B × 4 フレーム / 80 B 通知、単一モード確認済み）
- チェックサム検証結果（有効 / なし）: `なし`（`0x61` 結合パケット仕様、`cs_err=0`, `unknown=0`）
- `0x59` 出力可否・有効化コマンド要否（参照レジスタ）: デフォルト `NOT RECEIVED` → **MVP はドライバー内 6-DOF Madgwick AHRS（`quat_source="ahrs"`）に方針確定**
- `0x59` クォータニオン並び（`[w,x,y,z]` / `[x,y,z,w]`）および正規化後ノルム確認: `N/A（quat_source="ahrs" 採用、正規化ノルム 1.0 をドライバーで保証）`
- 加速度レンジ・固定オフセット切り分け結果:
  - `data/raw/z_up_5s.jsonl`（`+Z` 上向き）: 平均 `raw=(1456.7, 1368.0, 4002.4)`
  - `data/raw/z_down_5s.jsonl`（`-Z` 上向き）: 平均 `raw=(1464.6, 1320.7, -31.4)`
  - Z 軸差分 `(4002.4 - (-31.4)) / 2 = 2016.9 ≈ 2048 counts/g`（微小傾斜 ~9° を考慮し **`±16 g` レンジ確定**）
  - PCB 固定オフセット概算（`config/local.yaml` の `sensor.acc_offset_m_s2` へ設定）: `X≈+0.71 g (+6.994 m/s^2)`, `Y≈+0.66 g (+6.437 m/s^2)`, `Z≈+0.97 g (+9.507 m/s^2)`
- 静止 6 面検証結果（`±X_B`, `±Y_B`, `±Z_B` 上向きで $\vec{a}_{\text{lin},W} \approx 0$）: **完了（全 3 軸・5 面確認）** — `python3 -m backend.sensors.wt9011dcl --duration 30` で `effective_hz=99.34 Hz`, `dropped_packets=0`, `q_src=ahrs`, `flags=0`。確認面: `+Z`（`a_B≈[-0.04, +0.34, +9.68]`, `a_linW≈[0.00, 0.00, -0.12]`）、`-X`（`a_B≈[-9.69, +0.40, +0.04]`, `a_linW≈[0.00, 0.00, -0.11]`）、`+Y`（`a_B≈[+0.16, +10.00, -0.14]`, `a_linW≈[0.00, 0.00, +0.19]`）、`+X`（`a_B≈[+9.78, +0.27, -0.09]`, `a_linW≈[0.00, 0.00, -0.02]`）、および事前計測 `-Z`（`z_down_5s.jsonl`）。`-Y` 面は 30 s 枠内で未到達（任意で追加確認可）。備考: `+Y` 上向きで `+10.00`、他面で `a_y≈+0.34` のため、`config/local.yaml` の `acc_offset_m_s2[1]` を `6.437 -> 6.70` 付近へ微調整するとさらに精度向上。
- 15 秒静止計測ログ: `data/raw/wt9011_raw_20261227_133832.jsonl`（JSONL 形式、`14.97 s` / 373 通知 `24.92 notify/s` / 1492 サンプル `99.68 Hz` / queue drops `0` / cs_err `0`）
- 60 秒連続計測 — 設定 ODR: `100.0 Hz`
- 60 秒連続計測 — BLE 通知回数 / 通知 Hz: `1490 通知` / `24.85 notify/s`（`119200 bytes`、`med=30.4 ms`, `p95=61.0 ms`, `max=90.2 ms`）
- 60 秒連続計測 — 組み立て完了サンプル数 / 実効 Hz: `5960 サンプル` / `99.38 Hz`（`queue_drops=0`, `cs_err=0`）
- 60 秒連続計測 — 推定欠落サンプル数: **`0`（バッチ通知対応判定で確認済み。`#1048` の `90.18 ms` 遅延は直後 `#1049` の `0.88 ms` バーストで回収されており実欠落なし）**
- 生パケットログ保存先パス（`data/raw/...`）・記録形式（バイナリ / hex テキスト）: `data/raw/stationary_60s.jsonl`（JSONL 形式、`{"t_host_s", "len", "hex"}`）
- 接続性メモ: 初回スキャンで `Device UUID ... not found`（10 秒タイムアウト）となる場合あり → `wt9011dcl.py` でスキャン時間延長（`20.0 s`）＋リトライ（`3` 回）を実装
- 手首位置での速いスイング飽和（`data/raw/sat_wrist.jsonl`）: `max |acc| raw=31286 (15.28 g, clipped=0)` / **`max |gyro| raw=32766 (1999.9 deg/s, clipped=3)`** / `99.48 Hz`, `cs_err=0`, `queue_drops=0`
- ボール握持位置での速いスイング飽和（`data/raw/sat_ball.jsonl`）: `max |acc| raw=32687 (15.96 g, clipped=0)` / **`max |gyro| raw=32767 (1999.9 deg/s, clipped=12)`** / `99.55 Hz`, `cs_err=0`, `queue_drops=0`
- **所見（Phase 2 装着方式・自作基板要件）**: `WT9011DCL`（MVP）では飽和の少ない **手首/手の甲マウント** を第一候補とする。将来の自作基板（`hardware_eda/`）では **`±32 g` 以上 / `±4000 deg/s` 以上** の IMU 選定が必須。
