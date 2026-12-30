"""WT9011DCL / WT901BLE67 BLE IMU driver implementing backend.sensors.base.SensorSource.

See docs/sensors/wt9011dcl.md for hardware protocol and Phase 1 findings.
"""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
from collections.abc import AsyncIterator
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import time
from typing import Any

from backend.sensors.base import (
    ImuSample,
    QuatSource,
    SampleFlags,
    SensorCapabilities,
    SensorDisconnected,
    SensorSource,
    SensorStats,
)

G_M_S2 = 9.80665
ACC_RANGE_G = 16.0
GYRO_RANGE_DPS = 2000.0
CLIP_RAW_THRESHOLD = 32700
STD_11B_TYPES = frozenset({0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x5F})

Mat3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]
Vec3 = tuple[float, float, float]
Quat4 = tuple[float, float, float, float]

IDENTITY_MAT3: Mat3 = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


def _raw_to_acc_m_s2(raw: int) -> float:
    return (raw / 32768.0) * ACC_RANGE_G * G_M_S2


def _raw_to_gyro_rad_s(raw: int) -> float:
    return (raw / 32768.0) * GYRO_RANGE_DPS * (math.pi / 180.0)


def _mat_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def _mat_transpose(m: Mat3) -> Mat3:
    return (
        (m[0][0], m[1][0], m[2][0]),
        (m[0][1], m[1][1], m[2][1]),
        (m[0][2], m[1][2], m[2][2]),
    )


def _quat_to_rot(q: Quat4) -> Mat3:
    w, x, y, z = q
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def _rot_to_quat(m: Mat3) -> Quat4:
    """Convert proper orthogonal 3x3 matrix to unit quaternion [w, x, y, z]."""
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2][1] - m[1][2]) / s
        y = (m[0][2] - m[2][0]) / s
        z = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        w = (m[2][1] - m[1][2]) / s
        x = 0.25 * s
        y = (m[0][1] + m[1][0]) / s
        z = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        w = (m[0][2] - m[2][0]) / s
        x = (m[0][1] + m[1][0]) / s
        y = 0.25 * s
        z = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        w = (m[1][0] - m[0][1]) / s
        x = (m[0][2] + m[2][0]) / s
        y = (m[1][2] + m[2][1]) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / norm, x / norm, y / norm, z / norm)


def _normalize_quat(q: Quat4) -> Quat4 | None:
    norm = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if norm < 1e-6 or not math.isfinite(norm):
        return None
    inv = 1.0 / norm
    return (q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv)


def _validate_orthogonal_mat3(m: Mat3, tol: float = 1e-3) -> None:
    prod = _mat_mul(_mat_transpose(m), m)
    for i in range(3):
        for j in range(3):
            expected = 1.0 if i == j else 0.0
            if abs(prod[i][j] - expected) > tol:
                raise ValueError(f"pcb_to_body_rotation must be orthogonal (R^T R[{i},{j}]={prod[i][j]:.5f})")
    det = (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )
    if abs(det - 1.0) > tol:
        raise ValueError(f"pcb_to_body_rotation must be right-handed (det={det:.5f}, expected +1)")


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


@dataclass(frozen=True)
class Wt9011dclConfig:
    """Configuration for WT9011DCL / WT901BLE67 driver."""

    sensor_id: str = "wt9011dcl-01"
    device_name_prefix: str = "WT901BLE67"
    device_uuid: str | None = None
    service_uuid: str = "0000ffe5-0000-1000-8000-00805f9a34fb"
    notify_uuid: str = "0000ffe4-0000-1000-8000-00805f9a34fb"
    write_uuid: str = "0000ffe9-0000-1000-8000-00805f9a34fb"
    odr_hz: float = 100.0
    frames_per_notify: int = 4
    scan_timeout_s: float = 20.0
    connect_retries: int = 3
    retry_delay_s: float = 1.5
    queue_maxsize: int = 4096
    gap_threshold_factor: float = 1.8
    ble_jitter_margin_s: float = 0.065
    acc_offset_m_s2: Vec3 = (0.0, 0.0, 0.0)
    pcb_to_body_rotation: Mat3 = IDENTITY_MAT3
    ahrs_enabled: bool = True
    ahrs_beta: float = 0.1
    ahrs_acc_gate_m_s2: float = 2.0
    vendor_quat_order: str = "wxyz"

    def __post_init__(self) -> None:
        if self.odr_hz <= 0.0:
            raise ValueError("odr_hz must be positive")
        if self.frames_per_notify < 1:
            raise ValueError("frames_per_notify must be >= 1")
        if self.connect_retries < 1:
            raise ValueError("connect_retries must be >= 1")
        if self.queue_maxsize < 1:
            raise ValueError("queue_maxsize must be >= 1")
        if self.vendor_quat_order not in ("wxyz", "xyzw"):
            raise ValueError("vendor_quat_order must be 'wxyz' or 'xyzw'")
        _validate_orthogonal_mat3(self.pcb_to_body_rotation)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Wt9011dclConfig:
        sensor = data.get("sensor", {}) or {}
        ble = sensor.get("ble", {}) or {}
        ahrs = sensor.get("ahrs", {}) or {}
        gap = data.get("gap", {}) or {}

        raw_rot = sensor.get("pcb_to_body_rotation", IDENTITY_MAT3)
        rot: Mat3 = (
            (float(raw_rot[0][0]), float(raw_rot[0][1]), float(raw_rot[0][2])),
            (float(raw_rot[1][0]), float(raw_rot[1][1]), float(raw_rot[1][2])),
            (float(raw_rot[2][0]), float(raw_rot[2][1]), float(raw_rot[2][2])),
        )
        raw_off = sensor.get("acc_offset_m_s2", (0.0, 0.0, 0.0))
        acc_off: Vec3 = (float(raw_off[0]), float(raw_off[1]), float(raw_off[2]))

        return cls(
            sensor_id=str(sensor.get("sensor_id", cls.sensor_id)),
            device_name_prefix=str(sensor.get("device_name_prefix", cls.device_name_prefix)),
            device_uuid=ble.get("device_uuid"),
            service_uuid=str(ble.get("service_uuid") or cls.service_uuid),
            notify_uuid=str(ble.get("notify_uuid") or cls.notify_uuid),
            write_uuid=str(ble.get("write_uuid") or cls.write_uuid),
            odr_hz=float(sensor.get("odr_hz", cls.odr_hz)),
            frames_per_notify=int(ble.get("frames_per_notify", cls.frames_per_notify)),
            scan_timeout_s=float(ble.get("scan_timeout_s", cls.scan_timeout_s)),
            connect_retries=int(ble.get("connect_retries", cls.connect_retries)),
            retry_delay_s=float(ble.get("retry_delay_s", cls.retry_delay_s)),
            queue_maxsize=int(ble.get("queue_maxsize", cls.queue_maxsize)),
            gap_threshold_factor=float(gap.get("threshold_factor", cls.gap_threshold_factor)),
            ble_jitter_margin_s=float(gap.get("ble_jitter_margin_s", cls.ble_jitter_margin_s)),
            acc_offset_m_s2=acc_off,
            pcb_to_body_rotation=rot,
            ahrs_enabled=bool(ahrs.get("enabled", cls.ahrs_enabled)),
            ahrs_beta=float(ahrs.get("beta", cls.ahrs_beta)),
            ahrs_acc_gate_m_s2=float(ahrs.get("acc_gate_m_s2", cls.ahrs_acc_gate_m_s2)),
        )

    @classmethod
    def from_yaml_files(cls, default_path: str | Path, local_path: str | Path | None = None) -> Wt9011dclConfig:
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


class _MadgwickAhrs:
    """6-DOF Madgwick filter estimating Body (B) -> World (W) quaternion [w, x, y, z].

    Convention: at rest with Body specific force a_B, R(q) @ a_B aligns with +Z_W.
    High-G gating skips the accelerometer gradient step during dynamic throwing motion.
    """

    def __init__(self, dt_s: float, beta: float = 0.1, acc_gate_m_s2: float = 2.0) -> None:
        self._dt = dt_s
        self._beta = beta
        self._acc_gate = acc_gate_m_s2
        self._q: Quat4 | None = None

    def _init_from_acc(self, acc_b: Vec3) -> Quat4 | None:
        norm = math.sqrt(acc_b[0] * acc_b[0] + acc_b[1] * acc_b[1] + acc_b[2] * acc_b[2])
        if norm < 1e-6:
            return None
        ux, uy, uz = acc_b[0] / norm, acc_b[1] / norm, acc_b[2] / norm
        # Shortest rotation mapping u -> (0, 0, 1)
        if uz < -0.999999:
            q: Quat4 = (0.0, 1.0, 0.0, 0.0)
        else:
            q_raw: Quat4 = (1.0 + uz, uy, -ux, 0.0)
            q_norm = _normalize_quat(q_raw)
            if q_norm is None:
                return None
            q = q_norm
        self._q = q
        return q

    def reset(self) -> None:
        self._q = None

    def update(self, acc_b: Vec3, gyro_b: Vec3) -> Quat4 | None:
        if self._q is None:
            return self._init_from_acc(acc_b)

        qw, qx, qy, qz = self._q
        gx, gy, gz = gyro_b

        # Quaternion rate from angular velocity: 0.5 * q ⊗ [0, gx, gy, gz]
        q_dot_w = 0.5 * (-qx * gx - qy * gy - qz * gz)
        q_dot_x = 0.5 * (qw * gx + qy * gz - qz * gy)
        q_dot_y = 0.5 * (qw * gy - qx * gz + qz * gx)
        q_dot_z = 0.5 * (qw * gz + qx * gy - qy * gx)

        # Accelerometer gravity correction with high-G gate
        a_norm = math.sqrt(acc_b[0] * acc_b[0] + acc_b[1] * acc_b[1] + acc_b[2] * acc_b[2])
        if a_norm > 1e-6 and abs(a_norm - G_M_S2) <= self._acc_gate:
            ax, ay, az = acc_b[0] / a_norm, acc_b[1] / a_norm, acc_b[2] / a_norm
            # f_B(q) = R(q)^T @ [0, 0, 1]
            fx = 2.0 * (qx * qz - qw * qy) - ax
            fy = 2.0 * (qw * qx + qy * qz) - ay
            fz = (1.0 - 2.0 * (qx * qx + qy * qy)) - az

            # s = J^T @ f
            sw = -2.0 * qy * fx + 2.0 * qx * fy
            sx = 2.0 * qz * fx + 2.0 * qw * fy - 4.0 * qx * fz
            sy = -2.0 * qw * fx + 2.0 * qz * fy - 4.0 * qy * fz
            sz = 2.0 * qx * fx + 2.0 * qy * fy

            s_norm = math.sqrt(sw * sw + sx * sx + sy * sy + sz * sz)
            if s_norm > 1e-9:
                inv_s = self._beta / s_norm
                q_dot_w -= sw * inv_s
                q_dot_x -= sx * inv_s
                q_dot_y -= sy * inv_s
                q_dot_z -= sz * inv_s

        q_next = _normalize_quat(
            (
                qw + q_dot_w * self._dt,
                qx + q_dot_x * self._dt,
                qy + q_dot_y * self._dt,
                qz + q_dot_z * self._dt,
            )
        )
        if q_next is None:
            return None

        # Maintain hemisphere sign continuity (q and -q represent the same rotation)
        dot_prev = qw * q_next[0] + qx * q_next[1] + qy * q_next[2] + qz * q_next[3]
        if dot_prev < 0.0:
            q_next = (-q_next[0], -q_next[1], -q_next[2], -q_next[3])

        self._q = q_next
        return q_next


class Wt9011FrameDecoder:
    """Pure byte-stream decoder producing SI-unit ImuSample objects.

    Handles:
      - split or coalesced BLE notifications (bytearray stream sync on 0x55)
      - 20-byte BLE 5.0 0x61 packets (no checksum) and 11-byte 0x51/0x52/0x59 packets
      - PCB fixed accelerometer offset subtraction before pcb_to_body_rotation
      - driver-side 6-DOF Madgwick AHRS when 0x59 vendor quaternion is absent
      - batch-aware notification gap estimation (prevents false gaps on 4-frame bursts)
    """

    def __init__(self, config: Wt9011dclConfig) -> None:
        self._cfg = config
        self._buf = bytearray()
        self._rot_pcb_to_b: Mat3 = config.pcb_to_body_rotation
        self._rot_b_to_pcb: Mat3 = _mat_transpose(self._rot_pcb_to_b)
        self._ahrs = (
            _MadgwickAhrs(
                dt_s=1.0 / config.odr_hz,
                beta=config.ahrs_beta,
                acc_gate_m_s2=config.ahrs_acc_gate_m_s2,
            )
            if config.ahrs_enabled
            else None
        )

        self._seq = 0
        self._prev_notify_s: float | None = None
        self._first_sample_s: float | None = None
        self._last_sample_s: float | None = None
        self._rate_window: deque[tuple[float, int]] = deque()
        self._rate_window_s = 5.0
        self.dropped_packets = 0
        self.checksum_errors = 0
        self.emitted_samples = 0

        # Async 11-byte assembly state
        self._pending_acc: tuple[int, int, int] | None = None
        self._pending_gyro: tuple[int, int, int] | None = None
        self._last_vendor_quat_raw: tuple[int, int, int, int] | None = None
        self._prev_vendor_quat: Quat4 | None = None

    def _transform_vendor_quat(self, raw: tuple[int, int, int, int]) -> Quat4 | None:
        scaled = (raw[0] / 32768.0, raw[1] / 32768.0, raw[2] / 32768.0, raw[3] / 32768.0)
        if self._cfg.vendor_quat_order == "xyzw":
            q_pcb_w = _normalize_quat((scaled[3], scaled[0], scaled[1], scaled[2]))
        else:
            q_pcb_w = _normalize_quat(scaled)
        if q_pcb_w is None:
            return None
        # Avoid double axis transform: R_{B->W} = R_{PCB->W} * R_{PCB->B}^T
        rot_b_w = _mat_mul(_quat_to_rot(q_pcb_w), self._rot_b_to_pcb)
        q_b_w = _rot_to_quat(rot_b_w)
        if self._prev_vendor_quat is not None:
            p = self._prev_vendor_quat
            if p[0] * q_b_w[0] + p[1] * q_b_w[1] + p[2] * q_b_w[2] + p[3] * q_b_w[3] < 0.0:
                q_b_w = (-q_b_w[0], -q_b_w[1], -q_b_w[2], -q_b_w[3])
        self._prev_vendor_quat = q_b_w
        return q_b_w

    def _build_sample(
        self,
        t_host_s: float,
        acc_raw: tuple[int, int, int],
        gyro_raw: tuple[int, int, int],
        vendor_quat_raw: tuple[int, int, int, int] | None = None,
    ) -> ImuSample:
        flags = SampleFlags.NONE
        if max(abs(acc_raw[0]), abs(acc_raw[1]), abs(acc_raw[2])) >= CLIP_RAW_THRESHOLD:
            flags |= SampleFlags.ACC_CLIPPED
        if max(abs(gyro_raw[0]), abs(gyro_raw[1]), abs(gyro_raw[2])) >= CLIP_RAW_THRESHOLD:
            flags |= SampleFlags.GYRO_CLIPPED

        bx, by, bz = self._cfg.acc_offset_m_s2
        acc_pcb: Vec3 = (
            _raw_to_acc_m_s2(acc_raw[0]) - bx,
            _raw_to_acc_m_s2(acc_raw[1]) - by,
            _raw_to_acc_m_s2(acc_raw[2]) - bz,
        )
        # Also detect clipping in offset-corrected PCB units (internal MEMS saturation
        # can appear below |raw|>=32700 when a large factory offset is added afterwards).
        acc_clip_m_s2 = (ACC_RANGE_G - 0.25) * G_M_S2
        if max(abs(acc_pcb[0]), abs(acc_pcb[1]), abs(acc_pcb[2])) >= acc_clip_m_s2:
            flags |= SampleFlags.ACC_CLIPPED
        gyro_pcb: Vec3 = (
            _raw_to_gyro_rad_s(gyro_raw[0]),
            _raw_to_gyro_rad_s(gyro_raw[1]),
            _raw_to_gyro_rad_s(gyro_raw[2]),
        )

        acc_b = _mat_vec(self._rot_pcb_to_b, acc_pcb)
        gyro_b = _mat_vec(self._rot_pcb_to_b, gyro_pcb)

        quat_wxyz: Quat4 | None = None
        quat_source: QuatSource = "none"
        quat_valid = False

        if vendor_quat_raw is not None:
            q_v = self._transform_vendor_quat(vendor_quat_raw)
            if q_v is not None:
                quat_wxyz = q_v
                quat_source = "vendor"
                quat_valid = True
        elif self._ahrs is not None:
            q_a = self._ahrs.update(acc_b, gyro_b)
            if q_a is not None:
                quat_wxyz = q_a
                quat_source = "ahrs"
                quat_valid = True

        if not quat_valid:
            flags |= SampleFlags.QUAT_INVALID

        sample = ImuSample(
            seq=self._seq,
            t_host_s=t_host_s,
            t_sensor_s=None,
            acc_m_s2=acc_b,
            gyro_rad_s=gyro_b,
            quat_wxyz=quat_wxyz,
            quat_source=quat_source,
            quat_valid=quat_valid,
            mag_uT=None,
            gap_samples=0,
            flags=flags,
        )
        self._seq += 1
        self.emitted_samples += 1
        if self._first_sample_s is None:
            self._first_sample_s = t_host_s
        self._last_sample_s = t_host_s
        self._rate_window.append((t_host_s, self._seq))
        cutoff = t_host_s - self._rate_window_s
        while len(self._rate_window) > 1 and self._rate_window[0][0] < cutoff:
            self._rate_window.popleft()
        return sample

    def reset_transport_state(self) -> None:
        """Clear partial stream buffer, timing state, and AHRS orientation across reconnects (preserves seq)."""
        self._buf.clear()
        self._prev_notify_s = None
        self._pending_acc = None
        self._pending_gyro = None
        self._last_vendor_quat_raw = None
        self._prev_vendor_quat = None
        self._rate_window.clear()
        self._first_sample_s = None
        self._last_sample_s = None
        if self._ahrs is not None:
            self._ahrs.reset()

    def feed_notification(self, t_host_s: float, chunk: bytes) -> list[ImuSample]:
        """Parse one BLE notification chunk and apply batch-aware gap detection."""
        self._buf.extend(chunk)
        samples: list[ImuSample] = []

        while len(self._buf) >= 2:
            if self._buf[0] != 0x55:
                del self._buf[0]
                continue

            pkt_type = self._buf[1]

            if pkt_type == 0x61:
                if len(self._buf) < 20:
                    break
                frame = bytes(self._buf[:20])
                del self._buf[:20]
                ax, ay, az, gx, gy, gz, _r, _p, _y = struct.unpack_from("<9h", frame, 2)
                samples.append(self._build_sample(t_host_s, (ax, ay, az), (gx, gy, gz), vendor_quat_raw=None))
                continue

            if pkt_type == 0x71:
                if len(self._buf) < 20:
                    break
                del self._buf[:20]
                continue

            if pkt_type in STD_11B_TYPES:
                if len(self._buf) < 11:
                    break
                frame = bytes(self._buf[:11])
                if frame[10] != (sum(frame[:10]) & 0xFF):
                    self.checksum_errors += 1
                    del self._buf[0]
                    continue
                del self._buf[:11]
                if pkt_type == 0x51:
                    ax, ay, az, _t = struct.unpack_from("<4h", frame, 2)
                    self._pending_acc = (ax, ay, az)
                elif pkt_type == 0x52:
                    gx, gy, gz, _t = struct.unpack_from("<4h", frame, 2)
                    self._pending_gyro = (gx, gy, gz)
                elif pkt_type == 0x59:
                    self._last_vendor_quat_raw = struct.unpack_from("<4h", frame, 2)

                if self._pending_acc is not None and self._pending_gyro is not None:
                    acc_raw = self._pending_acc
                    gyro_raw = self._pending_gyro
                    self._pending_acc = None
                    self._pending_gyro = None
                    samples.append(
                        self._build_sample(t_host_s, acc_raw, gyro_raw, vendor_quat_raw=self._last_vendor_quat_raw)
                    )
                continue

            del self._buf[0]

        # Notification-batch gap detection
        if samples:
            if self._prev_notify_s is not None:
                dt_notify = t_host_s - self._prev_notify_s
                batch_frames = max(len(samples), self._cfg.frames_per_notify)
                batch_period = batch_frames / self._cfg.odr_hz
                threshold = max(
                    batch_period * self._cfg.gap_threshold_factor,
                    batch_period + self._cfg.ble_jitter_margin_s,
                )
                if dt_notify > threshold:
                    missed = max(1, int(round(dt_notify * self._cfg.odr_hz)) - len(samples))
                    self.dropped_packets += missed
                    first = samples[0]
                    samples[0] = ImuSample(
                        seq=first.seq,
                        t_host_s=first.t_host_s,
                        t_sensor_s=first.t_sensor_s,
                        acc_m_s2=first.acc_m_s2,
                        gyro_rad_s=first.gyro_rad_s,
                        quat_wxyz=first.quat_wxyz,
                        quat_source=first.quat_source,
                        quat_valid=first.quat_valid,
                        mag_uT=first.mag_uT,
                        gap_samples=missed,
                        flags=first.flags,
                    )
            self._prev_notify_s = t_host_s

        return samples

    def effective_hz(self) -> float:
        if len(self._rate_window) >= 2:
            t0, seq0 = self._rate_window[0]
            t1, seq1 = self._rate_window[-1]
            dt_win = t1 - t0
            if dt_win >= 0.5:
                return (seq1 - seq0) / dt_win
        if self._first_sample_s is None or self._last_sample_s is None:
            return 0.0
        elapsed = self._last_sample_s - self._first_sample_s
        if elapsed <= 0.0:
            return 0.0
        return self.emitted_samples / elapsed


class Wt9011dclSensor(SensorSource):
    """BLE SensorSource implementation for WitMotion WT9011DCL / WT901BLE67."""

    def __init__(self, config: Wt9011dclConfig | None = None) -> None:
        self._cfg = config or Wt9011dclConfig()
        self._decoder = Wt9011FrameDecoder(self._cfg)
        self._queue: asyncio.Queue[tuple[float, bytes] | None] = asyncio.Queue(maxsize=self._cfg.queue_maxsize)
        self._client: Any = None
        self._connected = False
        self._closing = False
        self._unexpected_disconnect = False
        self._queue_drops = 0

    def capabilities(self) -> SensorCapabilities:
        return SensorCapabilities(
            max_acc_g=ACC_RANGE_G,
            max_gyro_dps=GYRO_RANGE_DPS,
            supported_odr_hz=(10.0, 20.0, 50.0, 100.0, 200.0),
            has_quaternion=self._cfg.ahrs_enabled,
            has_magnetometer=False,
            has_hardware_timestamp=False,
        )

    def stats(self) -> SensorStats:
        return SensorStats(
            connected=self._connected,
            sensor_id=self._cfg.sensor_id,
            configured_hz=self._cfg.odr_hz,
            effective_hz=self._decoder.effective_hz(),
            dropped_packets=self._decoder.dropped_packets + self._queue_drops,
        )

    def _on_disconnect(self, _client: Any) -> None:
        self._connected = False
        if not self._closing:
            self._unexpected_disconnect = True
            try:
                self._queue.put_nowait(None)
            except asyncio.QueueFull:
                try:
                    self._queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
                self._queue_drops += 1
                try:
                    self._queue.put_nowait(None)
                except asyncio.QueueFull:
                    pass

    def _on_notify(self, _char: Any, data: bytearray) -> None:
        item = (time.monotonic(), bytes(data))
        try:
            self._queue.put_nowait(item)
        except asyncio.QueueFull:
            try:
                self._queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
            self._queue_drops += 1
            try:
                self._queue.put_nowait(item)
            except asyncio.QueueFull:
                pass

    async def _find_device(self, bleak_scanner: Any) -> Any:
        if self._cfg.device_uuid:
            dev = await bleak_scanner.find_device_by_address(
                self._cfg.device_uuid,
                timeout=self._cfg.scan_timeout_s,
            )
            if dev is not None:
                return dev

        target_prefix = self._cfg.device_name_prefix.lower()
        target_svc = self._cfg.service_uuid.lower()
        discovered = await bleak_scanner.discover(timeout=self._cfg.scan_timeout_s, return_adv=True)
        matches: list[tuple[int, Any]] = []
        for _addr, (dev, adv) in discovered.items():
            name = (dev.name or adv.local_name or "").lower()
            svcs = [s.lower() for s in (adv.service_uuids or [])]
            if (target_prefix and target_prefix in name) or (target_svc and target_svc in svcs):
                rssi = adv.rssi if adv.rssi is not None else -999
                matches.append((rssi, dev))
        if not matches:
            return None
        matches.sort(key=lambda item: item[0], reverse=True)
        return matches[0][1]

    async def connect(self) -> None:
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError as exc:
            raise RuntimeError(
                "bleak is required for live WT9011DCL BLE connection (`pip install -r backend/requirements.txt`)."
            ) from exc

        self._closing = False
        self._unexpected_disconnect = False
        # Drain any stale queue items (e.g. previous disconnect sentinel) and reset stream buffer
        while True:
            try:
                self._queue.get_nowait()
            except asyncio.QueueEmpty:
                break
        self._decoder.reset_transport_state()
        last_err: Exception | None = None

        for attempt in range(1, self._cfg.connect_retries + 1):
            try:
                dev = await self._find_device(BleakScanner)
                if dev is None:
                    raise RuntimeError(
                        f"WT9011 device not found (prefix={self._cfg.device_name_prefix!r}, "
                        f"attempt {attempt}/{self._cfg.connect_retries})."
                    )
                client = BleakClient(
                    dev,
                    timeout=self._cfg.scan_timeout_s,
                    disconnected_callback=self._on_disconnect,
                )
                await client.connect()
                await client.start_notify(self._cfg.notify_uuid, self._on_notify)
                self._client = client
                self._connected = True
                return
            except Exception as exc:
                last_err = exc
                if attempt < self._cfg.connect_retries:
                    await asyncio.sleep(self._cfg.retry_delay_s)

        raise RuntimeError(f"Failed to connect to WT9011 after {self._cfg.connect_retries} attempts: {last_err}")

    async def disconnect(self) -> None:
        self._closing = True
        self._connected = False
        client = self._client
        self._client = None
        if client is not None and getattr(client, "is_connected", False):
            try:
                await client.stop_notify(self._cfg.notify_uuid)
            except Exception:
                pass
            try:
                await client.disconnect()
            except Exception:
                pass
        try:
            self._queue.put_nowait(None)
        except asyncio.QueueFull:
            pass

    async def stream(self) -> AsyncIterator[ImuSample]:
        while True:
            item = await self._queue.get()
            if item is None:
                if self._unexpected_disconnect:
                    raise SensorDisconnected(f"{self._cfg.sensor_id} disconnected unexpectedly.")
                return
            t_host_s, payload = item
            for sample in self._decoder.feed_notification(t_host_s, payload):
                yield sample


def _replay_file(logfile: Path, cfg: Wt9011dclConfig) -> None:
    decoder = Wt9011FrameDecoder(cfg)
    samples: list[ImuSample] = []
    with logfile.open("r", encoding="utf-8") as fp:
        for line in fp:
            stripped = line.strip()
            if not stripped:
                continue
            rec = json.loads(stripped)
            samples.extend(decoder.feed_notification(float(rec["t_host_s"]), bytes.fromhex(rec["hex"])))

    if not samples:
        print("No samples decoded.")
        return

    acc_clips = sum(1 for s in samples if SampleFlags.ACC_CLIPPED in s.flags)
    gyro_clips = sum(1 for s in samples if SampleFlags.GYRO_CLIPPED in s.flags)
    gaps = sum(s.gap_samples for s in samples)
    mean_acc = tuple(sum(s.acc_m_s2[i] for s in samples) / len(samples) for i in range(3))
    mean_lin = [0.0, 0.0, 0.0]
    for s in samples:
        if s.quat_wxyz is not None:
            aw = _mat_vec(_quat_to_rot(s.quat_wxyz), s.acc_m_s2)
            mean_lin[0] += aw[0]
            mean_lin[1] += aw[1]
            mean_lin[2] += aw[2] - G_M_S2
    mean_lin = [c / len(samples) for c in mean_lin]
    last = samples[-1]
    print(f"Replay           : {logfile}")
    print(f"Samples          : {len(samples)} ({decoder.effective_hz():.2f} Hz effective)")
    print(f"Gap samples      : {gaps} (dropped_packets={decoder.dropped_packets})")
    print(f"Clipped (a / g)  : {acc_clips} / {gyro_clips}")
    print(f"Mean acc_B (m/s2): [{mean_acc[0]:+.3f}, {mean_acc[1]:+.3f}, {mean_acc[2]:+.3f}]")
    print(f"Mean a_lin (m/s2): [{mean_lin[0]:+.3f}, {mean_lin[1]:+.3f}, {mean_lin[2]:+.3f}]")
    print(f"Last sample      : quat_source={last.quat_source}, valid={last.quat_valid}, q={last.quat_wxyz}")


async def _run_live(cfg: Wt9011dclConfig, duration_s: float) -> None:
    sensor = Wt9011dclSensor(cfg)
    async with sensor:
        print(f"Connected to {cfg.sensor_id}. Streaming for {duration_s:.1f} s...")
        start = time.monotonic()
        last_print = start
        async for sample in sensor.stream():
            now = time.monotonic()
            if now - last_print >= 1.0:
                aw = _mat_vec(_quat_to_rot(sample.quat_wxyz), sample.acc_m_s2) if sample.quat_wxyz else (0.0, 0.0, 0.0)
                st = sensor.stats()
                print(
                    f"seq={sample.seq:5d} hz={st.effective_hz:5.1f} drops={st.dropped_packets} "
                    f"a_B=[{sample.acc_m_s2[0]:+6.2f},{sample.acc_m_s2[1]:+6.2f},{sample.acc_m_s2[2]:+6.2f}] "
                    f"a_linW=[{aw[0]:+6.2f},{aw[1]:+6.2f},{aw[2]-G_M_S2:+6.2f}] "
                    f"q_src={sample.quat_source} flags={int(sample.flags)}"
                )
                last_print = now
            if now - start >= duration_s:
                break
    print(f"Final stats: {sensor.stats()}")


def main() -> int:
    p = argparse.ArgumentParser(description="WT9011DCL driver CLI (live stream or offline JSONL replay)")
    p.add_argument("--config", default="config/default.yaml", help="Path to default YAML config")
    p.add_argument("--local-config", default="config/local.yaml", help="Optional local override YAML config")
    p.add_argument("--replay", default=None, help="Offline JSONL raw log path to replay")
    p.add_argument("--duration", type=float, default=10.0, help="Live stream duration in seconds (default: 10.0)")
    args = p.parse_args()

    default_path = Path(args.config)
    if default_path.is_file():
        try:
            cfg = Wt9011dclConfig.from_yaml_files(default_path, args.local_config)
        except RuntimeError:
            cfg = Wt9011dclConfig()
    else:
        cfg = Wt9011dclConfig()

    if args.replay:
        _replay_file(Path(args.replay), cfg)
        return 0
    asyncio.run(_run_live(cfg, args.duration))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
