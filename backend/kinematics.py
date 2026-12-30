"""Hardware-agnostic SI-unit kinematics engine and motion event analyzers.

See docs/02_specs.md Section 2 for the normative mathematical specification.
All inputs and outputs in this module strictly use SI units:
  - length: m
  - time: s
  - linear velocity: m/s
  - acceleration: m/s^2
  - angular velocity: rad/s
  - orientation: unit quaternion [w, x, y, z] rotating Body (B) -> World (W)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
from typing import Any, Literal

from backend.sensors.base import ImuSample, SampleFlags

Vec3 = tuple[float, float, float]
Quat4 = tuple[float, float, float, float]
Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]
DiscardReason = Literal["packet_gap", "rate_mismatch", "saturated", "quat_invalid"]

IDENTITY_QUAT: Quat4 = (1.0, 0.0, 0.0, 0.0)
ZERO_VEC3: Vec3 = (0.0, 0.0, 0.0)
DEFAULT_GRAVITY_M_S2 = 9.80665


# ---------------------------------------------------------------------------
# Pure math utilities (unit-tested in tests/test_frame.py)
# ---------------------------------------------------------------------------

def vec_norm(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def vec_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vec_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def quat_normalize(q: Quat4) -> Quat4 | None:
    norm = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if norm < 1e-6 or not math.isfinite(norm):
        return None
    inv = 1.0 / norm
    return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)


def quat_conj(q: Quat4) -> Quat4:
    return (q[0], -q[1], -q[2], -q[3])


def quat_mul(q1: Quat4, q2: Quat4) -> Quat4:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_to_rot(q: Quat4) -> Mat3:
    """Convert unit quaternion [w, x, y, z] to 3x3 rotation matrix."""
    w, x, y, z = q
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def rotate_vec(q: Quat4, v: Vec3) -> Vec3:
    """Rotate vector v by unit quaternion q (B -> W when q = q_{B->W})."""
    r = quat_to_rot(q)
    return (
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    )


def quat_shortest_arc(u: Vec3, v: Vec3) -> Quat4:
    """Return unit quaternion rotating vector u onto vector v along the shortest arc.

    When v = (0, 0, 1), the rotation axis lies strictly in the XY plane so yaw is unchanged.
    """
    un = vec_norm(u)
    vn = vec_norm(v)
    if un < 1e-9 or vn < 1e-9:
        return IDENTITY_QUAT
    ua = (u[0] / un, u[1] / un, u[2] / un)
    va = (v[0] / vn, v[1] / vn, v[2] / vn)
    dot = vec_dot(ua, va)
    if dot > 0.999999:
        return IDENTITY_QUAT
    if dot < -0.999999:
        # Pick any unit vector orthogonal to ua (in XY plane when ua is vertical)
        ref: Vec3 = (1.0, 0.0, 0.0) if abs(ua[0]) < 0.9 else (0.0, 1.0, 0.0)
        axis = vec_cross(ua, ref)
        an = vec_norm(axis)
        return (0.0, axis[0] / an, axis[1] / an, axis[2] / an)
    c = vec_cross(ua, va)
    q = quat_normalize((1.0 + dot, c[0], c[1], c[2]))
    return q if q is not None else IDENTITY_QUAT


def remove_gravity(
    acc_b: Vec3,
    quat_wxyz: Quat4,
    gravity_m_s2: float = DEFAULT_GRAVITY_M_S2,
    bias_w: Vec3 = ZERO_VEC3,
    tilt_corr_q: Quat4 = IDENTITY_QUAT,
) -> Vec3:
    """Transform Body specific force to World frame and remove gravity & residual bias."""
    q_corr = quat_mul(tilt_corr_q, quat_wxyz)
    qn = quat_normalize(q_corr)
    if qn is None:
        return ZERO_VEC3
    a_w = rotate_vec(qn, acc_b)
    return (
        a_w[0] - bias_w[0],
        a_w[1] - bias_w[1],
        a_w[2] - gravity_m_s2 - bias_w[2],
    )


def trapezoid_integrate(
    acc_lin_list: list[Vec3],
    dt_s: float,
    v0: Vec3 = ZERO_VEC3,
) -> list[Vec3]:
    """Integrate World linear acceleration using fixed-step trapezoidal rule.

    Does NOT perform double integration to position (prohibited in MVP).
    """
    if not acc_lin_list:
        return []
    velocities: list[Vec3] = [v0]
    vx, vy, vz = v0
    half_dt = 0.5 * dt_s
    for i in range(1, len(acc_lin_list)):
        a0 = acc_lin_list[i - 1]
        a1 = acc_lin_list[i]
        vx += (a0[0] + a1[0]) * half_dt
        vy += (a0[1] + a1[1]) * half_dt
        vz += (a0[2] + a1[2]) * half_dt
        velocities.append((vx, vy, vz))
    return velocities


def compute_tip_velocity_world(
    v_sensor_w: Vec3,
    omega_b: Vec3,
    r_hand_b: Vec3,
    quat_corr_wxyz: Quat4,
) -> Vec3:
    """Compute equivalent fingertip velocity in World frame at a single instant t_r."""
    v_rot_b = vec_cross(omega_b, r_hand_b)
    v_rot_w = rotate_vec(quat_corr_wxyz, v_rot_b)
    return (
        v_sensor_w[0] + v_rot_w[0],
        v_sensor_w[1] + v_rot_w[1],
        v_sensor_w[2] + v_rot_w[2],
    )


def compute_arm_angle_rad(quat_corr_wxyz: Quat4) -> float:
    """Elevation angle of Body +X_B axis relative to World horizontal (XY) plane [rad].

    Uses atan2 for numerical stability near +-90 deg.
    """
    u_w = rotate_vec(quat_corr_wxyz, (1.0, 0.0, 0.0))
    return math.atan2(u_w[2], math.hypot(u_w[0], u_w[1]))


def compute_release_vector_world(v_tip_w: Vec3) -> Vec3:
    n = vec_norm(v_tip_w)
    if n < 1e-9:
        return ZERO_VEC3
    inv = 1.0 / n
    return (v_tip_w[0] * inv, v_tip_w[1] * inv, v_tip_w[2] * inv)


# ---------------------------------------------------------------------------
# Configuration & SI result dataclasses
# ---------------------------------------------------------------------------

def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


@dataclass(frozen=True)
class KinematicsConfig:
    """Parameters controlling stillness detection, pitch extraction, and quality gating."""

    odr_hz: float = 100.0
    gravity_m_s2: float = DEFAULT_GRAVITY_M_S2
    r_hand_m: Vec3 = (0.12, 0.0, 0.0)
    discard_on_clipping: bool = True
    max_dropped_samples_in_pitch: int = 2
    max_rate_deviation_pct: float = 10.0

    omega_still_rad_s: float = 0.15
    acc_still_m_s2: float = 0.5
    still_min_duration_s: float = 0.3

    acc_trigger_m_s2: float = 45.0
    gyro_trigger_rad_s: float = 14.0
    min_hand_speed_m_s: float = 2.8
    pre_buffer_s: float = 0.4
    post_buffer_s: float = 0.3
    min_pitch_duration_s: float = 0.15
    max_pitch_duration_s: float = 1.5

    def __post_init__(self) -> None:
        if self.odr_hz <= 0.0:
            raise ValueError("odr_hz must be positive")
        if self.gravity_m_s2 <= 0.0:
            raise ValueError("gravity_m_s2 must be positive")

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> KinematicsConfig:
        sensor = data.get("sensor", {}) or {}
        gap = data.get("gap", {}) or {}
        zupt = data.get("zupt", {}) or {}
        pd = data.get("pitch_detection", {}) or {}
        kin = data.get("kinematics", {}) or {}
        raw_r = kin.get("r_hand_m", cls.r_hand_m)
        r_hand: Vec3 = (float(raw_r[0]), float(raw_r[1]), float(raw_r[2]))
        return cls(
            odr_hz=float(sensor.get("odr_hz", cls.odr_hz)),
            gravity_m_s2=float(kin.get("gravity_m_s2", cls.gravity_m_s2)),
            r_hand_m=r_hand,
            discard_on_clipping=bool(kin.get("discard_on_clipping", cls.discard_on_clipping)),
            max_dropped_samples_in_pitch=int(gap.get("max_dropped_samples_in_pitch", cls.max_dropped_samples_in_pitch)),
            max_rate_deviation_pct=float(gap.get("max_rate_deviation_pct", cls.max_rate_deviation_pct)),
            omega_still_rad_s=float(zupt.get("omega_still_rad_s", cls.omega_still_rad_s)),
            acc_still_m_s2=float(zupt.get("acc_still_m_s2", cls.acc_still_m_s2)),
            still_min_duration_s=float(zupt.get("min_duration_s", cls.still_min_duration_s)),
            acc_trigger_m_s2=float(pd.get("acc_trigger_m_s2", cls.acc_trigger_m_s2)),
            gyro_trigger_rad_s=float(pd.get("gyro_trigger_rad_s", cls.gyro_trigger_rad_s)),
            min_hand_speed_m_s=float(pd.get("min_hand_speed_m_s", cls.min_hand_speed_m_s)),
            pre_buffer_s=float(pd.get("pre_buffer_s", cls.pre_buffer_s)),
            post_buffer_s=float(pd.get("post_buffer_s", cls.post_buffer_s)),
            min_pitch_duration_s=float(pd.get("min_pitch_duration_s", cls.min_pitch_duration_s)),
            max_pitch_duration_s=float(pd.get("max_pitch_duration_s", cls.max_pitch_duration_s)),
        )

    @classmethod
    def from_yaml_files(cls, default_path: str | Path, local_path: str | Path | None = None) -> KinematicsConfig:
        try:
            import yaml
        except ImportError as exc:
            raise RuntimeError("PyYAML is required to load YAML config files (`pip install PyYAML`).") from exc
        cfg = yaml.safe_load(Path(default_path).read_text(encoding="utf-8")) or {}
        if local_path is not None:
            lp = Path(local_path)
            if lp.is_file():
                override = yaml.safe_load(lp.read_text(encoding="utf-8")) or {}
                cfg = _deep_merge(cfg, override)
        return cls.from_dict(cfg)


@dataclass(frozen=True)
class PitchMetricsSi:
    """Single-pitch metrics strictly in SI units."""

    hand_speed_m_s: float
    tip_speed_m_s: float
    peak_gyro_rad_s: float
    arm_angle_rad: float
    release_vector_world: Vec3


@dataclass(frozen=True)
class PitchWaveformSi:
    """Single-pitch time-series norms strictly in SI units."""

    t_s: list[float]
    acc_norm_m_s2: list[float]
    gyro_norm_rad_s: list[float]


@dataclass(frozen=True)
class PitchResultSi:
    pitch_id: str
    timestamp_host_s: float
    sample_rate_hz: float
    metrics: PitchMetricsSi
    waveform: PitchWaveformSi
    acc_clipped: bool = False
    gyro_clipped: bool = False


@dataclass(frozen=True)
class PitchDiscard:
    reason: DiscardReason
    timestamp_host_s: float
    details: str = ""


AnalysisEvent = PitchResultSi | PitchDiscard


# ---------------------------------------------------------------------------
# Sport-agnostic analyzer interface & ShadowPitchAnalyzer state machine
# ---------------------------------------------------------------------------

class MotionAnalyzer(ABC):
    """Base interface separating shared physics from sport-specific event detection."""

    @abstractmethod
    def process(self, sample: ImuSample) -> AnalysisEvent | None:
        """Consume one ImuSample and emit an AnalysisEvent when a motion completes."""

    @abstractmethod
    def reset(self) -> None:
        """Reset all internal state buffers and estimates."""


class ShadowPitchAnalyzer(MotionAnalyzer):
    """Real-time shadow-pitch event detector and SI kinematics analyzer.

    State machine: IDLE -> PITCHING -> POST_BUFFER -> finalize -> IDLE.
    Enforces:
      - Stillness window (IDLE only): tilt alignment -> residual bias re-estimation -> ZUPT.
      - No ZUPT inside an active pitching window.
      - Fixed dt = 1 / odr_hz trapezoidal velocity integration (no position double integration).
      - Discard on quat_invalid, packet_gap, rate_mismatch, or saturated (when enabled).
    """

    def __init__(self, config: KinematicsConfig | None = None) -> None:
        self._cfg = config or KinematicsConfig()
        self._dt = 1.0 / self._cfg.odr_hz
        self._min_still_samples = max(1, int(round(self._cfg.still_min_duration_s * self._cfg.odr_hz)))
        self._pre_buf_len = max(1, int(round(self._cfg.pre_buffer_s * self._cfg.odr_hz)))
        self._post_buf_len = max(1, int(round(self._cfg.post_buffer_s * self._cfg.odr_hz)))
        self._min_pitch_samples = max(2, int(round(self._cfg.min_pitch_duration_s * self._cfg.odr_hz)))
        self._max_pitch_samples = max(self._min_pitch_samples + 1, int(round(self._cfg.max_pitch_duration_s * self._cfg.odr_hz)))
        self._rate_win_len = max(50, int(round(2.5 * self._cfg.odr_hz)))

        self._pitch_counter = 0
        self.reset()

    def reset(self) -> None:
        self._state: Literal["IDLE", "PITCHING", "POST_BUFFER"] = "IDLE"
        self._tilt_corr_q: Quat4 = IDENTITY_QUAT
        self._acc_bias_w: Vec3 = ZERO_VEC3
        self._velocity_w: Vec3 = ZERO_VEC3

        self._still_run: deque[ImuSample] = deque(maxlen=self._min_still_samples)
        self._still_seqs: set[int] = set()
        self._last_still_seq: int | None = None
        self._pre_buf: deque[ImuSample] = deque(maxlen=self._pre_buf_len)
        self._rate_window: deque[tuple[float, int]] = deque(maxlen=self._rate_win_len)

        self._pitch_samples: list[ImuSample] = []
        self._pitch_tilt_q: Quat4 = IDENTITY_QUAT
        self._pitch_bias_w: Vec3 = ZERO_VEC3
        self._post_count = 0

    @property
    def tilt_corr_q(self) -> Quat4:
        return self._tilt_corr_q

    @property
    def acc_bias_w(self) -> Vec3:
        return self._acc_bias_w

    @property
    def velocity_w(self) -> Vec3:
        return self._velocity_w

    def _is_still(self, sample: ImuSample) -> bool:
        if not sample.quat_valid or sample.quat_wxyz is None:
            return False
        if SampleFlags.QUAT_INVALID in sample.flags:
            return False
        return (
            vec_norm(sample.gyro_rad_s) < self._cfg.omega_still_rad_s
            and abs(vec_norm(sample.acc_m_s2) - self._cfg.gravity_m_s2) < self._cfg.acc_still_m_s2
        )

    def _update_stillness(self, sample: ImuSample) -> None:
        if not self._is_still(sample):
            self._still_run.clear()
            return

        self._still_run.append(sample)
        if len(self._still_run) < self._min_still_samples:
            return

        # Step 1: mean world acceleration using current raw quaternion
        n = float(len(self._still_run))
        sx = sy = sz = 0.0
        for s in self._still_run:
            assert s.quat_wxyz is not None
            aw = rotate_vec(s.quat_wxyz, s.acc_m_s2)
            sx += aw[0]
            sy += aw[1]
            sz += aw[2]
        a_w_mean: Vec3 = (sx / n, sy / n, sz / n)

        # Step 2: shortest-arc tilt correction to +Z_W (leaves yaw unchanged)
        q_tilt = quat_shortest_arc(a_w_mean, (0.0, 0.0, 1.0))

        # Step 3: re-estimate residual acceleration bias after tilt alignment
        bx = by = bz = 0.0
        for s in self._still_run:
            assert s.quat_wxyz is not None
            a_lin = remove_gravity(
                s.acc_m_s2,
                s.quat_wxyz,
                gravity_m_s2=self._cfg.gravity_m_s2,
                bias_w=ZERO_VEC3,
                tilt_corr_q=q_tilt,
            )
            bx += a_lin[0]
            by += a_lin[1]
            bz += a_lin[2]

        # Step 4: ZUPT (IDLE state only)
        self._tilt_corr_q = q_tilt
        self._acc_bias_w = (bx / n, by / n, bz / n)
        self._velocity_w = ZERO_VEC3
        self._last_still_seq = sample.seq
        self._still_seqs.add(sample.seq)

    def _is_triggered(self, sample: ImuSample) -> bool:
        return (
            vec_norm(sample.acc_m_s2) >= self._cfg.acc_trigger_m_s2
            or vec_norm(sample.gyro_rad_s) >= self._cfg.gyro_trigger_rad_s
        )

    def _is_below_end_threshold(self, sample: ImuSample) -> bool:
        return (
            vec_norm(sample.acc_m_s2) < 0.5 * self._cfg.acc_trigger_m_s2
            and vec_norm(sample.gyro_rad_s) < 0.5 * self._cfg.gyro_trigger_rad_s
        )

    def _rolling_effective_hz(self) -> float | None:
        if len(self._rate_window) < 20:
            return None
        t0, seq0 = self._rate_window[0]
        t1, seq1 = self._rate_window[-1]
        dt = t1 - t0
        if dt < 0.5:
            return None
        return (seq1 - seq0) / dt

    def _select_t0_slice(self) -> list[ImuSample]:
        pre = list(self._pre_buf)
        if not pre:
            return []
        # Prefer the most recent confirmed stillness-window tail in pre_buf
        for idx in range(len(pre) - 1, -1, -1):
            if pre[idx].seq == self._last_still_seq or pre[idx].seq in self._still_seqs:
                return pre[idx:]
        # Fallback: last individual still sample in pre_buf
        for idx in range(len(pre) - 1, -1, -1):
            if self._is_still(pre[idx]):
                return pre[idx:]
        # Final fallback: pre_buffer_s upper bound
        return pre

    def _finalize_pitch(self) -> AnalysisEvent | None:
        samples = self._pitch_samples
        tilt_q = self._pitch_tilt_q
        bias_w = self._pitch_bias_w

        # Return to IDLE immediately
        self._state = "IDLE"
        self._pitch_samples = []
        self._post_count = 0
        self._still_run.clear()
        self._pre_buf.clear()

        if len(samples) < self._min_pitch_samples:
            return None

        # Composite gate: require both acceleration and gyro energy to suppress wrist-flick false triggers
        peak_acc_cand = max(vec_norm(s.acc_m_s2) for s in samples)
        peak_gyro_cand = max(vec_norm(s.gyro_rad_s) for s in samples)
        if peak_acc_cand < 0.8 * self._cfg.acc_trigger_m_s2 or peak_gyro_cand < 0.8 * self._cfg.gyro_trigger_rad_s:
            return None

        last_ts = samples[-1].t_host_s

        # 1. Quaternion validity
        for s in samples:
            if not s.quat_valid or s.quat_wxyz is None or (SampleFlags.QUAT_INVALID in s.flags):
                return PitchDiscard(reason="quat_invalid", timestamp_host_s=last_ts, details=f"seq={s.seq}")

        # 2. Packet gap check (driver-owned gap_samples only; skip leading boundary t0)
        total_gaps = sum(s.gap_samples for s in samples[1:])
        if total_gaps > self._cfg.max_dropped_samples_in_pitch:
            return PitchDiscard(
                reason="packet_gap",
                timestamp_host_s=last_ts,
                details=f"gap_samples={total_gaps} > {self._cfg.max_dropped_samples_in_pitch}",
            )

        # 3. Effective Hz deviation check over rolling window (avoids short-window BLE quantization false hits)
        eff_hz = self._rolling_effective_hz()
        if eff_hz is not None:
            dev_pct = abs(eff_hz - self._cfg.odr_hz) / self._cfg.odr_hz * 100.0
            if dev_pct > self._cfg.max_rate_deviation_pct:
                return PitchDiscard(
                    reason="rate_mismatch",
                    timestamp_host_s=last_ts,
                    details=f"effective_hz={eff_hz:.2f}, configured={self._cfg.odr_hz:.2f}, dev={dev_pct:.1f}%",
                )

        # 4. Sensor clipping check
        acc_clipped = any(SampleFlags.ACC_CLIPPED in s.flags for s in samples)
        gyro_clipped = any(SampleFlags.GYRO_CLIPPED in s.flags for s in samples)
        if self._cfg.discard_on_clipping and (acc_clipped or gyro_clipped):
            for s in samples:
                if (SampleFlags.ACC_CLIPPED in s.flags) or (SampleFlags.GYRO_CLIPPED in s.flags):
                    return PitchDiscard(
                        reason="saturated",
                        timestamp_host_s=last_ts,
                        details=f"seq={s.seq}, flags={int(s.flags)}",
                    )

        # Valid pitch: compute SI kinematics with fixed dt = 1 / odr_hz
        acc_lin_list: list[Vec3] = []
        t_s: list[float] = []
        acc_norm_m_s2: list[float] = []
        gyro_norm_rad_s: list[float] = []
        peak_gyro = -1.0
        idx_r = 0

        for i, s in enumerate(samples):
            assert s.quat_wxyz is not None
            a_lin = remove_gravity(
                s.acc_m_s2,
                s.quat_wxyz,
                gravity_m_s2=self._cfg.gravity_m_s2,
                bias_w=bias_w,
                tilt_corr_q=tilt_q,
            )
            acc_lin_list.append(a_lin)
            t_s.append(round(i * self._dt, 6))
            acc_norm_m_s2.append(vec_norm(s.acc_m_s2))
            gn = vec_norm(s.gyro_rad_s)
            gyro_norm_rad_s.append(gn)
            if gn > peak_gyro:
                peak_gyro = gn
                idx_r = i

        velocities = trapezoid_integrate(acc_lin_list, self._dt, v0=ZERO_VEC3)
        self._velocity_w = velocities[-1]

        s_r = samples[idx_r]
        assert s_r.quat_wxyz is not None
        q_corr_r = quat_normalize(quat_mul(tilt_q, s_r.quat_wxyz)) or IDENTITY_QUAT
        v_hand_w = velocities[idx_r]
        hand_speed_m_s = vec_norm(v_hand_w)
        if hand_speed_m_s < self._cfg.min_hand_speed_m_s:
            return None
        v_tip_w = compute_tip_velocity_world(v_hand_w, s_r.gyro_rad_s, self._cfg.r_hand_m, q_corr_r)

        self._pitch_counter += 1
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        pitch_id = f"{stamp}-{self._pitch_counter:03d}"

        return PitchResultSi(
            pitch_id=pitch_id,
            timestamp_host_s=last_ts,
            sample_rate_hz=self._cfg.odr_hz,
            metrics=PitchMetricsSi(
                hand_speed_m_s=hand_speed_m_s,
                tip_speed_m_s=vec_norm(v_tip_w),
                peak_gyro_rad_s=peak_gyro,
                arm_angle_rad=compute_arm_angle_rad(q_corr_r),
                release_vector_world=compute_release_vector_world(v_tip_w),
            ),
            waveform=PitchWaveformSi(
                t_s=t_s,
                acc_norm_m_s2=acc_norm_m_s2,
                gyro_norm_rad_s=gyro_norm_rad_s,
            ),
            acc_clipped=acc_clipped,
            gyro_clipped=gyro_clipped,
        )

    def process(self, sample: ImuSample) -> AnalysisEvent | None:
        self._rate_window.append((sample.t_host_s, sample.seq))

        if self._state == "IDLE":
            self._update_stillness(sample)
            if self._is_triggered(sample):
                self._pitch_samples = self._select_t0_slice()
                self._pitch_samples.append(sample)
                # Snapshot tilt correction and residual bias for the entire pitch window
                self._pitch_tilt_q = self._tilt_corr_q
                self._pitch_bias_w = self._acc_bias_w
                self._state = "PITCHING"
                self._post_count = 0
                return None
            self._pre_buf.append(sample)
            # Keep bounded still_seqs set trimmed to pre_buf horizon
            if len(self._still_seqs) > self._pre_buf_len * 4:
                min_seq = self._pre_buf[0].seq
                self._still_seqs = {q for q in self._still_seqs if q >= min_seq}
            return None

        # Active throwing states: NEVER run stillness/ZUPT here
        self._pitch_samples.append(sample)
        if len(self._pitch_samples) >= self._max_pitch_samples:
            return self._finalize_pitch()

        if self._state == "PITCHING":
            if self._is_below_end_threshold(sample):
                self._state = "POST_BUFFER"
                self._post_count = 1
            return None

        # POST_BUFFER
        if self._is_triggered(sample):
            self._state = "PITCHING"
            self._post_count = 0
            return None
        self._post_count += 1
        if self._post_count >= self._post_buf_len:
            return self._finalize_pitch()
        return None


# Reserved sport analyzer extension points (docs/02_specs.md Section 2.0)

class GolfSwingAnalyzer(MotionAnalyzer):
    """Reserved extension point for golf swing analysis."""

    def process(self, sample: ImuSample) -> AnalysisEvent | None:
        raise NotImplementedError("GolfSwingAnalyzer is reserved for future phases.")

    def reset(self) -> None:
        raise NotImplementedError("GolfSwingAnalyzer is reserved for future phases.")


class BattingAnalyzer(MotionAnalyzer):
    """Reserved extension point for batting swing analysis."""

    def process(self, sample: ImuSample) -> AnalysisEvent | None:
        raise NotImplementedError("BattingAnalyzer is reserved for future phases.")

    def reset(self) -> None:
        raise NotImplementedError("BattingAnalyzer is reserved for future phases.")
