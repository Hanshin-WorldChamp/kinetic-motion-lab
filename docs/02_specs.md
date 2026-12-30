# システム仕様書

> [!NOTE]
> 本文書は、**共通 IMU サンプル契約・数理モデル・WebSocket JSON スキーマの正本**である。
> 特定センサー（WT9011DCL）固有の BLE UUID・パケット形式・レジスタ・基板軸写像は [docs/sensors/wt9011dcl.md](sensors/wt9011dcl.md) を参照すること。

## 1. 共通 IMU サンプル契約 (`backend/sensors/base.py`)

`backend/sensors/base.py` は通信方式（BLE / UART / UDP 等）に依存しない共通データ型（`ImuSample` / `SampleFlags` / `SensorCapabilities` / `SensorStats` / `SensorDisconnected`）と抽象供給インターフェース `SensorSource` のみを定義する。BLE 接続・再接続・UUID・バイナリデコード・基板軸変換はすべて各ドライバー実装の内部に閉じ込める。

### 1.1 `ImuSample` フィールド契約（SI 単位）

| フィールド | 型 | 単位 / 形式 | 意味・規約 |
|---|---|---|---|
| `seq` | `int` | 連番 | ドライバー単位の単調増加連番（0 始まり）。 |
| `t_host_s` | `float` | `s` | ホスト単調時刻（`time.monotonic()`）。**ギャップ検出・実効 Hz 計測専用**とし、積分 $\Delta t$ には使わない。 |
| `t_sensor_s` | `float \| None` | `s` | センサー側タイムスタンプ。非対応機（WT9011DCL 等）は `None`。 |
| `acc_m_s2` | `tuple[float, float, float]` | `m/s^2` | ボディ座標系 (B) の比力加速度。静止・`+Z_B` 鉛直上向きで `[0, 0, +9.80665]` となる符号規約。 |
| `gyro_rad_s` | `tuple[float, float, float]` | `rad/s` | ボディ座標系 (B) の角速度。 |
| `quat_wxyz` | `tuple[float, float, float, float] \| None` | 無次元（単位長） | クォータニオン `[w, x, y, z]`（スカラー先頭）。**ボディ座標系 (B) → 世界座標系 (W)** の回転 $R(q)$ を表す。単位長へ正規化し、ノルム `< 1e-6` の異常値は棄却して `None` とする。 |
| `quat_source` | `Literal["vendor", "ahrs", "none"]` | 列挙 | 姿勢の出所（ベンダー AHRS / ドライバー内 AHRS / なし）。 |
| `quat_valid` | `bool` | 真偽値 | `False` のとき、解析層は当該サンプルの姿勢依存演算を行わない。 |
| `mag_uT` | `tuple[float, float, float] \| None` | `μT` | 地磁気ベクトル（9 軸将来拡張用。MVP では `None` 可）。 |
| `gap_samples` | `int` | サンプル数 | 直前サンプルからの推定欠落サンプル数（欠落なしは `0`）。**ドライバー層のみが付与**する。 |
| `flags` | `SampleFlags` | `IntFlag` | 品質フラグ（`NONE`, `ACC_CLIPPED`, `GYRO_CLIPPED`, `QUAT_INVALID`, `PARTIAL`）。 |

### 1.2 座標系と回転規約

- **ボディ座標系 (B)**（右手系）:
  - `+X_B`: 指先方向（前腕〜手先軸に沿う向き）
  - `+Z_B`: 手背外向き法線
  - `+Y_B`: $Z_B \times X_B$（右手親指側）
- **世界座標系 (W)**（右手系）:
  - `+Z_W`: 鉛直上向き
  - 重力加速度定数: $g = 9.80665\text{ m/s}^2$（`config/default.yaml` の `kinematics.gravity_m_s2`）
- **回転変換の向き**:
  - 任意ベクトル $\vec{v}_B$ の世界座標系への変換は $\vec{v}_W = R(q)\vec{v}_B$ とする。
- **基板→ボディ変換行列と二重軸変換の禁止**:
  - $R_{\text{PCB}\to B}$ は基板座標系の列ベクトルをボディ座標系へ写す直交行列（$\vec{v}_B = R_{\text{PCB}\to B}\vec{v}_{\text{PCB}}$）と定義する。
  - ベンダー AHRS クォータニオン $q_{\text{PCB}\to W}$ を利用するドライバーは、加速度・角速度へ $R_{\text{PCB}\to B}$ を適用したうえで、クォータニオンにも次式を適用して `quat_wxyz` を生成すること。
    $$R_{B\to W} = R_{\text{PCB}\to W}\, R_{\text{PCB}\to B}^T$$
- **クォータニオン連続性・正規化**:
  - 補間・フィルタ処理時は必ず単位長正規化を行い、直前サンプルと内積が負（$\text{dot}(q_{\text{prev}}, q) < 0$）の場合は $-q$ に反転させて符号連続性を保つ。

### 1.3 伝送路非依存インターフェース (`SensorSource`)

- **必須ライフサイクル・供給契約**:
  - `async def connect(self) -> None`
  - `async def disconnect(self) -> None`
  - `async def __aenter__(self) -> SensorSource` / `async def __aexit__(...) -> None`
  - `async def stream(self) -> AsyncIterator[ImuSample]`（主供給契約）
  - `def stats(self) -> SensorStats`（`connected`, `sensor_id`, `configured_hz`, `effective_hz`, `dropped_packets`）
  - `def capabilities(self) -> SensorCapabilities`
- **異常切断**:
  - 正常終了（明示的な `disconnect()`）と区別するため、異常切断時は `base.py` 定義の `SensorDisconnected` 例外を送出する。
- **バックプレッシャ**:
  - 各ドライバーは内部に有界 `asyncio.Queue` を持ち、満杯時は**最古サンプルを破棄**して `dropped_packets` に加算する（受信コールバックをブロックさせない）。
- **`SensorCapabilities`（dataclass）**:
  - `max_acc_g: float`, `max_gyro_dps: float`, `supported_odr_hz: tuple[float, ...]`, `has_quaternion: bool`, `has_magnetometer: bool`, `has_hardware_timestamp: bool`
- **非対象（Phase 3+ 拡張）**:
  - MVP は単一センサー接続前提とする（複数センサー同時接続は `sensor_id` をキーとした Phase 3+ 拡張）。
  - ランタイムでのレンジ・ODR 変更・キャリブレーション API も Phase 3+ 拡張とする。
- `bleak` の型・BLE UUID・シリアルポート名・UDP ソケット引数などは基底インターフェースに持ち込まない。

### 1.4 時刻・欠落・品質破棄ポリシー

- **積分刻み**: 設定 ODR に基づく固定値 $\Delta t = 1 / f_{\text{ODR}}$（`config/default.yaml` の `sensor.odr_hz`）を用いる。BLE 到着時刻の揺らぎ（数 ms〜十数 ms）を速度積分へ混入させない。
- **`gap_samples` の責務一本化**: 欠落推定はドライバー層が連番または到着時刻差（$\Delta t_{\text{host}} > \text{threshold\_factor} / f_{\text{ODR}}$）から算出して付与する。連番を持たない機種（WT9011DCL 等）は到着間隔推定とする。**解析層は `gap_samples` を再推定・二重カウントしない**。
- **破棄条件と `last_discard_reason`**:
  1. `"packet_gap"`: 投球区間 $[t_0, t_{\text{end}}]$ の総 `gap_samples` が `gap.max_dropped_samples_in_pitch`（初期値 `2`）を超えた場合。
  2. `"rate_mismatch"`: 投球区間の実効 Hz が `configured_hz` から `±gap.max_rate_deviation_pct`（初期値 `10.0%`）を超えた場合（固定 $\Delta t$ による系統誤差を防止）。
  3. `"saturated"`: `kinematics.discard_on_clipping: true` のもと、投球区間内に `ACC_CLIPPED` または `GYRO_CLIPPED` を含む場合。**`ACC_CLIPPED` 判定**は、センサー内部オフセット加算によって生値フルスケール判定をすり抜ける事象を防ぐため、生値判定（`|raw| >= 32700`）に加えて **PCB オフセット減算後の物理レンジ上限（`|a_pcb_i| >= (max_acc_g - 0.25) * g`）** でも検知する。
  4. `"quat_invalid"`: 投球区間内に `quat_valid == False` または `QUAT_INVALID` のサンプルが含まれ、姿勢計算が成立しない場合。

---

## 2. 数理モデル (`backend/kinematics.py`)

**入力契約**: `kinematics` の入力はすべて SI。`acc` は `m/s^2`、`gyro` は `rad/s`、`quat` は `[w, x, y, z]`、$R(q)$ はボディ座標系 (B) → 世界座標系 (W)。

### 2.0 種目拡張点（スポーツ非依存コアと種目別解析器の分離）

- 共通物理演算（座標変換、重力除去、静止判定、バイアス推定、台形積分）と種目固有のイベント検出・指標算出を分離する。
- 種目別解析器は `MotionAnalyzer` インターフェースを実装する構成とし、クラス名のみ予約する:
  - MVP: `ShadowPitchAnalyzer`
  - 将来予約: `GolfSwingAnalyzer`, `BattingAnalyzer`

### 2.1 重力除去と世界座標変換

クォータニオン $q(t)$（B → W）を用いてボディ座標系の比力加速度 $\vec{a}_B(t)$ を世界座標系へ変換し、重力ベクトルと静止窓で推定した残留加速度バイアス $\vec{b}_{a,W}$ を差し引く。

$$\vec{a}_{\text{lin},W}(t) = R(q(t))\vec{a}_B(t) - \begin{bmatrix}0 \\ 0 \\ g\end{bmatrix} - \vec{b}_{a,W}$$

- **静止 6 面検証（必須）**: `±X_B`, `±Y_B`, `±Z_B` の各軸を鉛直上向きにして静止させた全 6 姿勢で $\vec{a}_{\text{lin},W} \approx \vec{0}$ となることを確認する。これによりクォータニオン並び・加速度符号・$R_{\text{PCB}\to B}$ 転置方向を同時に検証する。

### 2.2 静止区間検知・バイアス推定・ZUPT

- **静止判定条件**: 以下の 2 条件が連続 $T_{\text{still}}$ 秒以上続いた区間を「静止窓」とみなす。
  - $\|\vec{\omega}_B(t)\| < \omega_{\text{still}}$
  - $\left|\|\vec{a}_B(t)\| - g\right| < a_{\text{still}}$
  - 設定キー（初期値は `config/default.yaml`、実機チューニングは Phase 4）:
    - `zupt.omega_still_rad_s`
    - `zupt.acc_still_m_s2`
    - `zupt.min_duration_s`
- **静止窓で行う処理（順序固定）**:
  1. 窓内の平均世界加速度 $\bar{\vec{a}}_W = \operatorname{mean}(R(q)\vec{a}_B)$ を算出する。
  2. $\bar{\vec{a}}_W / \|\bar{\vec{a}}_W\|$ を $[0, 0, 1]^T$ へ移す最短回転クォータニオン $q_{\text{tilt}}$ を生成し、左から掛けてロール・ピッチ傾きを整合させる（$q_{\text{corr}} = q_{\text{tilt}} \otimes q$。ヨーは重力で観測不可のため補正しない）。
  3. 整合後の姿勢 $q_{\text{corr}}$ を用いて残留加速度バイアス $\vec{b}_{a,W}$ を再推定する（必要に応じてジャイロバイアス $\vec{b}_{\omega,B}$ も平均推定する）。
  4. 並進速度を $\vec{v}_W = \vec{0}$ にリセットする（ZUPT）。
- **ヨードリフトの影響範囲**: 速さノルム（$v_{\text{hand}}$, $v_{\text{tip}}$）およびアームアングル（仰角）は Z 軸まわりのヨー回転に不変だが、`release_vector_world` の水平方位および速度ベクトルの水平向きはヨー誤差の影響を受ける。
- **適用範囲の厳守**: 速度を $\vec{0}$ にリセットするのは **静止窓** と **切り出した投球の開始点 $t_0$** のみ。**投球区間の途中では ZUPT を行わない**。

### 2.3 投球イベント切り出しと並進速度積分

- 設定閾値（`pitch_detection.acc_trigger_m_s2`, `pitch_detection.gyro_trigger_rad_s`, `pre_buffer_s`, `post_buffer_s`, `min_pitch_duration_s`, `max_pitch_duration_s`）を用いて 1 球区間 $[t_0, t_{\text{end}}]$ を切り出す。
- **$t_0$ の定義**: トリガー直前に確認できた**最後の静止窓の末尾**を正とする。`pitch_detection.pre_buffer_s` は静止窓が見つからない場合のフォールバック上限として位置付ける。
- $\vec{v}_W(t_0) = \vec{0}$ を初期条件とし、固定刻み $\Delta t = 1 / f_{\text{ODR}}$ で台形積分する。

$$\vec{v}_W(t_i) = \vec{v}_W(t_{i-1}) + \frac{\vec{a}_{\text{lin},W}(t_{i-1}) + \vec{a}_{\text{lin},W}(t_i)}{2}\,\Delta t$$

- **二重積分の禁止**: 加速度の二重積分による 3D 位置軌道推定はドリフト誤差が時間とともに二乗増大するため、MVP では実装しない。

### 2.4 指先相当点の速さとフォーム指標

- **リリース時刻 $t_r$**: 投球区間 $[t_0, t_{\text{end}}]$ 内で単一の時刻 $t_r$ を定める。MVP 初期定義は合成角速度最大時刻 $t_r = \arg\max_{t \in [t_0, t_{\text{end}}]} \|\vec{\omega}_B(t)\|$ とする（フォロースルー側にピークがある投げ方や飽和の影響を受け得るため、Phase 4 で検証・調整する）。
- **手先（センサー取付点）並進速さ**:
  $$v_{\text{hand}}(t_r) = \|\vec{v}_W(t_r)\| \quad [\text{m/s}]$$
- **指先相当点の速さ（MVP の球速目安）**:
  別時刻ピークのスカラー加算は禁止し、必ず同一時刻 $t_r$ のベクトル和で算出する。
  $$\vec{v}_{\text{tip},W}(t_r) = \vec{v}_W(t_r) + R(q(t_r))\left(\vec{\omega}_B(t_r) \times \vec{r}_{\text{hand},B}\right)$$
  $$v_{\text{tip}}(t_r) = \|\vec{v}_{\text{tip},W}(t_r)\| \quad [\text{m/s}]$$
  - $\vec{\omega}_B(t_r)$ は `rad/s`、$\vec{r}_{\text{hand},B}$ は**剛体仮定に基づく「センサー取付点 → 指先相当点」のオフセットベクトル**（単位: `m`、設定キー: `kinematics.r_hand_m`）。
  - シャドーピッチには実球がないため、リリース効率係数 $k$ は実測照合手順を定義するまで式に含めない。
- **最大合成角速度**:
  $$\omega_{\text{peak}} = \max_{t \in [t_0, t_{\text{end}}]} \|\vec{\omega}_B(t)\| \quad [\text{rad/s}]$$
- **アームアングル (`arm_angle_deg`)**:
  ボディ座標系 `+X_B` を前腕〜手先軸と一致させた装着前提のもと、リリース時刻 $t_r$ における世界座標の単位ベクトル $\vec{u}_W(t_r) = R(q(t_r))[1, 0, 0]^T$ の**水平面（XY 平面）からの仰角**（`-90°`〜`+90°`、水平 `0°`、鉛直上向き `+90°`）として定義する。垂直付近での数値安定性のため `atan2` を用いる。
  $$\theta_{\text{arm}}(t_r) = \operatorname{atan2}\!\left(u_{W,z}(t_r),\; \sqrt{u_{W,x}(t_r)^2 + u_{W,y}(t_r)^2}\right) \times \frac{180}{\pi} \quad [\text{deg}]$$
- **リリース方向単位ベクトル (`release_vector_world`)**:
  $\|\vec{v}_{\text{tip},W}(t_r)\| > 0$ のとき $\hat{d}_W(t_r) = \vec{v}_{\text{tip},W}(t_r) / \|\vec{v}_{\text{tip},W}(t_r)\|$（ゼロ時は `[0.0, 0.0, 0.0]`）。

---

## 3. WebSocket 配信データ形式 (`backend/server.py` → `frontend/`)

- **単位変換境界**: `backend/kinematics.py` の出力は SI 単位のみとする。`km/h`（`× 3.6`）、`deg/s`（`× 180/π`）、`g`（`÷ 9.80665`）への変換は、`backend/server.py` のシリアライズ直前境界でのみ行う。
- **バージョニング**: すべてのメッセージに `"schema_version": 1` を含める。
- **メッセージ種別**: MVP では `status` と `pitch_result` の 2 種に限定する。バッテリー残量は実機 BLE 特性が確認できるまで含めない。

### 3.1 `status` メッセージ

```json
{
  "schema_version": 1,
  "type": "status",
  "timestamp": 1766730000.0,
  "connected": true,
  "sensor_id": "wt9011dcl-01",
  "configured_hz": 100.0,
  "effective_hz": 98.4,
  "dropped_packets": 1,
  "last_discard_reason": null
}
```

- `last_discard_reason`: `null` | `"packet_gap"` | `"rate_mismatch"` | `"saturated"` | `"quat_invalid"`。

### 3.2 `pitch_result` メッセージ

```json
{
  "schema_version": 1,
  "type": "pitch_result",
  "pitch_id": "20261226-154829-001",
  "timestamp": 1766730000.123,
  "sample_rate_hz": 100.0,
  "metrics": {
    "hand_speed_kmh": 84.2,
    "tip_speed_kmh": 112.6,
    "peak_gyro_dps": 1840.3,
    "arm_angle_deg": 42.0
  },
  "release_vector_world": [0.78, 0.41, 0.47],
  "quality": {
    "acc_clipped": false,
    "gyro_clipped": false
  },
  "waveform": {
    "t_s": [0.0, 0.01, 0.02],
    "acc_norm_g": [1.0, 1.4, 2.8],
    "gyro_norm_dps": [12.0, 85.0, 310.0]
  }
}
```

- `pitch_id`: 複数球の重ね合わせ比較・ベスト投球参照のための一意識別子。
- `quality`: 相対練習モード（`discard_on_clipping: false`）時に当該投球区間内で加速度／角速度飽和が発生していたかを UI へ明示するためのフラグ（`acc_clipped`, `gyro_clipped`）。
- `waveform.t_s`: $t_0$ を `0.0` とした固定刻み $\Delta t = 1 / f_{\text{ODR}}$ の相対時刻配列（`s`）。
