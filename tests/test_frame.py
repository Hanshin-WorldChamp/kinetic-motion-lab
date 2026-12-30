"""Unit and regression tests for coordinate frames, kinematics, quality gating, and WS serialization."""

from __future__ import annotations

import json
import math
from pathlib import Path
import struct
import sys

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from backend.kinematics import (
    DEFAULT_GRAVITY_M_S2,
    KinematicsConfig,
    PitchDiscard,
    PitchResultSi,
    ShadowPitchAnalyzer,
    compute_arm_angle_rad,
    compute_tip_velocity_world,
    quat_mul,
    quat_shortest_arc,
    quat_to_rot,
    remove_gravity,
    rotate_vec,
    vec_norm,
)
from backend.sensors.base import ImuSample, SampleFlags, SensorStats
from backend.sensors.wt9011dcl import (
    Wt9011dclConfig,
    Wt9011FrameDecoder,
    _mat_vec,
    _quat_to_rot,
)
from backend.server import serialize_pitch_result, serialize_status

G = DEFAULT_GRAVITY_M_S2


def _make_sample(
    seq: int,
    t_host_s: float,
    acc_b: tuple[float, float, float] = (0.0, 0.0, G),
    gyro_b: tuple[float, float, float] = (0.0, 0.0, 0.0),
    quat_wxyz: tuple[float, float, float, float] | None = (1.0, 0.0, 0.0, 0.0),
    quat_valid: bool = True,
    gap_samples: int = 0,
    flags: SampleFlags = SampleFlags.NONE,
) -> ImuSample:
    return ImuSample(
        seq=seq,
        t_host_s=t_host_s,
        t_sensor_s=None,
        acc_m_s2=acc_b,
        gyro_rad_s=gyro_b,
        quat_wxyz=quat_wxyz,
        quat_source="ahrs" if quat_valid else "none",
        quat_valid=quat_valid,
        gap_samples=gap_samples,
        flags=flags,
    )


def _feed_still(analyzer: ShadowPitchAnalyzer, start_seq: int, start_t: float, count: int = 40, **kwargs):
    seq = start_seq
    t = start_t
    for _ in range(count):
        ev = analyzer.process(_make_sample(seq, t, **kwargs))
        assert ev is None
        seq += 1
        t += 0.01
    return seq, t


def _feed_synthetic_throw(
    analyzer: ShadowPitchAnalyzer,
    start_seq: int,
    start_t: float,
    acc_val: float = 50.0,
    gyro_val: float = 16.0,
    throw_samples: int = 25,
    post_samples: int = 35,
    dt_s: float = 0.01,
    gap_at: int | None = None,
    gap_count: int = 0,
    flag_at: int | None = None,
    flag_val: SampleFlags = SampleFlags.NONE,
    quat_invalid_at: int | None = None,
):
    seq = start_seq
    t = start_t
    events = []
    for i in range(throw_samples):
        g = gap_count if (gap_at == i) else 0
        f = flag_val if (flag_at == i) else SampleFlags.NONE
        qv = False if (quat_invalid_at == i) else True
        q = None if not qv else (1.0, 0.0, 0.0, 0.0)
        # Forward +X acceleration + gravity on +Z, pitching around +Y (gyro ramps to peak near release)
        gy = gyro_val if i == throw_samples - 1 else gyro_val * 0.9
        ev = analyzer.process(
            _make_sample(
                seq,
                t,
                acc_b=(acc_val, 0.0, G),
                gyro_b=(0.0, gy, 0.0),
                quat_wxyz=q,
                quat_valid=qv,
                gap_samples=g,
                flags=f,
            )
        )
        if ev is not None:
            events.append(ev)
        seq += 1
        t += dt_s

    for _ in range(post_samples):
        ev = analyzer.process(_make_sample(seq, t))
        if ev is not None:
            events.append(ev)
        seq += 1
        t += dt_s
    return events


def test_stationary_six_faces_gravity_removal():
    faces = [
        (G, 0.0, 0.0),
        (-G, 0.0, 0.0),
        (0.0, G, 0.0),
        (0.0, -G, 0.0),
        (0.0, 0.0, G),
        (0.0, 0.0, -G),
    ]
    for acc_b in faces:
        q = quat_shortest_arc(acc_b, (0.0, 0.0, 1.0))
        a_lin = remove_gravity(acc_b, q, gravity_m_s2=G)
        assert vec_norm(a_lin) < 1e-6, (acc_b, a_lin)


def test_known_omega_cross_r_and_parallel_axis():
    v_sensor_w = (10.0, 2.0, -1.0)
    r_hand_b = (0.12, 0.0, 0.0)

    # Pure parallel pronation (omega // r_hand) adds zero tangential velocity
    v_tip_par = compute_tip_velocity_world(v_sensor_w, (20.0, 0.0, 0.0), r_hand_b, (1.0, 0.0, 0.0, 0.0))
    assert math.isclose(v_tip_par[0], v_sensor_w[0], abs_tol=1e-9)
    assert math.isclose(v_tip_par[1], v_sensor_w[1], abs_tol=1e-9)
    assert math.isclose(v_tip_par[2], v_sensor_w[2], abs_tol=1e-9)

    # omega_b = (0, 0, 10) x (0.12, 0, 0) = (0, 1.2, 0); rotate +90 deg around Z -> (-1.2, 0, 0)
    half = math.pi / 4.0
    q_90z = (math.cos(half), 0.0, 0.0, math.sin(half))
    v_tip = compute_tip_velocity_world(v_sensor_w, (0.0, 0.0, 10.0), r_hand_b, q_90z)
    assert math.isclose(v_tip[0], 8.8, abs_tol=1e-6)
    assert math.isclose(v_tip[1], 2.0, abs_tol=1e-6)
    assert math.isclose(v_tip[2], -1.0, abs_tol=1e-6)


def test_no_double_axis_transform_vendor_quat():
    # Non-identity R_{PCB->B}: +90 deg around Z
    rot_pcb_to_b = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    # Non-identity vendor q_{PCB->W}: +30 deg around X
    half = math.radians(15.0)
    q_pcb_w = (math.cos(half), math.sin(half), 0.0, 0.0)
    raw_q = tuple(int(round(c * 32767)) for c in q_pcb_w)

    def frame11(ptype: int, vals: tuple[int, int, int, int]) -> bytes:
        body = bytes([0x55, ptype]) + struct.pack("<4h", *vals)
        return body + bytes([sum(body) & 0xFF])

    acc_raw = (600, -1200, 1800, 0)
    pkt = frame11(0x59, raw_q) + frame11(0x51, acc_raw) + frame11(0x52, (0, 0, 0, 0))
    dec = Wt9011FrameDecoder(Wt9011dclConfig(pcb_to_body_rotation=rot_pcb_to_b, vendor_quat_order="wxyz"))
    sample = dec.feed_notification(1.0, pkt)[0]
    assert sample.quat_source == "vendor" and sample.quat_valid and sample.quat_wxyz is not None

    # Reference: rotate PCB vector directly by q_{PCB->W}
    a_pcb = tuple((v / 32768.0) * 16.0 * G for v in acc_raw[:3])
    expected_w = _mat_vec(_quat_to_rot(q_pcb_w), a_pcb)
    actual_w = _mat_vec(_quat_to_rot(sample.quat_wxyz), sample.acc_m_s2)
    for e, a in zip(expected_w, actual_w):
        assert math.isclose(e, a, abs_tol=1e-2), (expected_w, actual_w)


def test_stillness_tilt_alignment_bias_and_yaw_invariance():
    # 3 deg pitch tilt + small residual bias
    half_tilt = math.radians(1.5)
    q_tilted = (math.cos(half_tilt), 0.0, math.sin(half_tilt), 0.0)
    acc_b = (0.08, -0.05, G + 0.12)

    analyzer = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
    _feed_still(analyzer, 0, 0.0, count=40, acc_b=acc_b, quat_wxyz=q_tilted)
    a_lin = remove_gravity(acc_b, q_tilted, G, bias_w=analyzer.acc_bias_w, tilt_corr_q=analyzer.tilt_corr_q)
    assert vec_norm(a_lin) < 1e-6
    assert vec_norm(analyzer.velocity_w) == 0.0

    # Yaw invariance: rotating initial orientation by 65 deg around Z leaves speed norms and arm elevation invariant
    results = []
    for yaw_deg in (0.0, 65.0):
        az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
        hy = math.radians(yaw_deg / 2.0)
        q_yaw = (math.cos(hy), 0.0, 0.0, math.sin(hy))
        seq, t = _feed_still(az, 0, 0.0, count=40, quat_wxyz=q_yaw)
        for i in range(25):
            gy = 16.0 if i == 24 else 14.5
            ev = az.process(_make_sample(seq, t, acc_b=(50.0, 0.0, G), gyro_b=(0.0, gy, 0.0), quat_wxyz=q_yaw))
            assert ev is None
            seq += 1
            t += 0.01
        for _ in range(35):
            ev = az.process(_make_sample(seq, t, quat_wxyz=q_yaw))
            if ev is not None:
                results.append(ev)
            seq += 1
            t += 0.01
    assert len(results) == 2 and all(isinstance(r, PitchResultSi) for r in results)
    r0, r1 = results[0].metrics, results[1].metrics
    assert math.isclose(r0.hand_speed_m_s, r1.hand_speed_m_s, abs_tol=1e-6)
    assert math.isclose(r0.tip_speed_m_s, r1.tip_speed_m_s, abs_tol=1e-6)
    assert math.isclose(r0.arm_angle_rad, r1.arm_angle_rad, abs_tol=1e-6)


def test_no_mid_throw_zupt():
    # Throw accelerates for 20 samples, briefly holds 1g still for 35 samples (> still_min_duration_s),
    # then accelerates again before settling. Mid-throw 1g MUST NOT reset velocity to 0.
    az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, acc_trigger_m_s2=25.0, gyro_trigger_rad_s=8.0, post_buffer_s=0.5))
    seq, t = _feed_still(az, 0, 0.0, count=40)

    # First burst: +20 m/s^2 horizontal for 0.2s -> v_x ~ 4.0 m/s
    for _ in range(20):
        az.process(_make_sample(seq, t, acc_b=(20.0, 0.0, G), gyro_b=(0.0, 10.0, 0.0)))
        seq += 1
        t += 0.01
    # Mid-throw quiet pause (35 samples = 0.35s < post_buffer_s=0.5s)
    for _ in range(35):
        az.process(_make_sample(seq, t, acc_b=(0.0, 0.0, G), gyro_b=(0.0, 0.0, 0.0)))
        seq += 1
        t += 0.01
    # Second burst: +20 m/s^2 horizontal for 0.1s with gyro peak on the final sample
    for i in range(10):
        gy = 18.0 if i == 9 else 10.0
        az.process(_make_sample(seq, t, acc_b=(20.0, 0.0, G), gyro_b=(0.0, gy, 0.0)))
        seq += 1
        t += 0.01
    events = []
    for _ in range(60):
        ev = az.process(_make_sample(seq, t))
        if ev is not None:
            events.append(ev)
        seq += 1
        t += 0.01

    assert len(events) == 1 and isinstance(events[0], PitchResultSi)
    # Without mid-throw ZUPT: 4.0 (burst 1) + 0.1 (ramp) + 1.8 (9 intervals) = 5.9 m/s.
    # If mid-throw ZUPT had fired during the 35-sample pause, hand_speed would be ~1.9 m/s.
    assert math.isclose(events[0].metrics.hand_speed_m_s, 5.9, abs_tol=1e-6), events[0].metrics


def test_arm_angle_atan2_stability():
    # Horizontal: 0 deg
    assert math.isclose(math.degrees(compute_arm_angle_rad((1.0, 0.0, 0.0, 0.0))), 0.0, abs_tol=1e-6)
    # +45 deg around Y gives +X rotated downward by +45 deg; -45 deg around Y gives +45 deg elevation
    q_up45 = (math.cos(-math.pi / 8), 0.0, math.sin(-math.pi / 8), 0.0)
    assert math.isclose(math.degrees(compute_arm_angle_rad(q_up45)), 45.0, abs_tol=1e-6)
    # Straight up: +90 deg
    q_up90 = (math.cos(-math.pi / 4), 0.0, math.sin(-math.pi / 4), 0.0)
    assert math.isclose(math.degrees(compute_arm_angle_rad(q_up90)), 90.0, abs_tol=1e-6)
    # Straight down: -90 deg
    q_dn90 = (math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0)
    assert math.isclose(math.degrees(compute_arm_angle_rad(q_dn90)), -90.0, abs_tol=1e-6)


def test_discard_reasons():
    # 1. packet_gap
    az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, max_dropped_samples_in_pitch=2))
    seq, t = _feed_still(az, 0, 0.0)
    evs = _feed_synthetic_throw(az, seq, t, gap_at=5, gap_count=4)
    assert len(evs) == 1 and isinstance(evs[0], PitchDiscard) and evs[0].reason == "packet_gap"

    # 2. quat_invalid
    az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
    seq, t = _feed_still(az, 0, 0.0)
    evs = _feed_synthetic_throw(az, seq, t, quat_invalid_at=5)
    assert len(evs) == 1 and isinstance(evs[0], PitchDiscard) and evs[0].reason == "quat_invalid"

    # 3. saturated (discard_on_clipping=True vs False)
    az_strict = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, discard_on_clipping=True))
    seq, t = _feed_still(az_strict, 0, 0.0)
    evs = _feed_synthetic_throw(az_strict, seq, t, flag_at=10, flag_val=SampleFlags.GYRO_CLIPPED)
    assert len(evs) == 1 and isinstance(evs[0], PitchDiscard) and evs[0].reason == "saturated"

    az_allow = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, discard_on_clipping=False))
    seq, t = _feed_still(az_allow, 0, 0.0)
    evs = _feed_synthetic_throw(az_allow, seq, t, flag_at=10, flag_val=SampleFlags.GYRO_CLIPPED)
    assert len(evs) == 1 and isinstance(evs[0], PitchResultSi)

    # 4. rate_mismatch (effective ~50 Hz when configured for 100 Hz)
    az_rate = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, max_rate_deviation_pct=10.0))
    seq = 0
    t = 0.0
    for _ in range(40):
        az_rate.process(_make_sample(seq, t))
        seq += 1
        t += 0.02  # 50 Hz
    evs = _feed_synthetic_throw(az_rate, seq, t, dt_s=0.02)
    assert len(evs) == 1 and isinstance(evs[0], PitchDiscard) and evs[0].reason == "rate_mismatch"


def test_websocket_serialization_contract():
    st = SensorStats(connected=True, sensor_id="wt9011dcl-01", configured_hz=100.0, effective_hz=99.34, dropped_packets=1)
    st_msg = serialize_status(st, last_discard_reason="packet_gap", timestamp=1766730000.0)
    assert st_msg["schema_version"] == 1
    assert st_msg["type"] == "status"
    assert set(st_msg.keys()) == {
        "schema_version", "type", "timestamp", "connected", "sensor_id",
        "configured_hz", "effective_hz", "dropped_packets", "last_discard_reason",
    }
    json.dumps(st_msg)

    az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
    seq, t = _feed_still(az, 0, 0.0)
    evs = _feed_synthetic_throw(az, seq, t)
    assert len(evs) == 1 and isinstance(evs[0], PitchResultSi)
    res_msg = serialize_pitch_result(evs[0], gravity_m_s2=G, timestamp=1766730000.123)
    assert res_msg["schema_version"] == 1
    assert res_msg["type"] == "pitch_result"
    assert set(res_msg.keys()) == {
        "schema_version", "type", "pitch_id", "timestamp",
        "sample_rate_hz", "metrics", "release_vector_world", "quality", "waveform",
    }
    assert set(res_msg["quality"].keys()) == {"acc_clipped", "gyro_clipped"}
    assert set(res_msg["metrics"].keys()) == {"hand_speed_kmh", "tip_speed_kmh", "peak_gyro_dps", "arm_angle_deg"}
    assert set(res_msg["waveform"].keys()) == {"t_s", "acc_norm_g", "gyro_norm_dps"}
    assert math.isclose(res_msg["metrics"]["hand_speed_kmh"], evs[0].metrics.hand_speed_m_s * 3.6, abs_tol=0.05)
    assert math.isclose(res_msg["metrics"]["peak_gyro_dps"], math.degrees(evs[0].metrics.peak_gyro_rad_s), abs_tol=0.2)
    json.dumps(res_msg)


def _replay_log(path: Path, acc_offset: tuple[float, float, float]) -> list[ImuSample]:
    dec = Wt9011FrameDecoder(Wt9011dclConfig(acc_offset_m_s2=acc_offset))
    samples: list[ImuSample] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        r = json.loads(line)
        samples.extend(dec.feed_notification(float(r["t_host_s"]), bytes.fromhex(r["hex"])))
    return samples


def test_real_logs_regression():
    off = (6.994, 6.437, 9.507)
    s60_path = REPO_ROOT / "data/raw/stationary_60s.jsonl"
    sw_path = REPO_ROOT / "data/raw/sat_wrist.jsonl"
    if not s60_path.is_file() or not sw_path.is_file():
        pytest.skip("Real Phase 1 logs not available in data/raw/")

    # stationary_60s: zero gaps and zero false pitch triggers
    s60 = _replay_log(s60_path, off)
    assert sum(s.gap_samples for s in s60) == 0
    az60 = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
    evs60 = [ev for s in s60 if (ev := az60.process(s)) is not None]
    assert evs60 == [], f"Unexpected events on stationary_60s: {evs60}"

    # sat_wrist: with discard_on_clipping=True expect saturated discard; False yields valid PitchResultSi
    sw = _replay_log(sw_path, off)
    az_strict = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, discard_on_clipping=True))
    evs_strict = [ev for s in sw if (ev := az_strict.process(s)) is not None]
    assert any(isinstance(ev, PitchDiscard) and ev.reason == "saturated" for ev in evs_strict), evs_strict

    az_allow = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0, discard_on_clipping=False))
    evs_allow = [ev for s in sw if (ev := az_allow.process(s)) is not None]
    results = [ev for ev in evs_allow if isinstance(ev, PitchResultSi)]
    assert len(results) >= 1, evs_allow
    assert all(r.metrics.tip_speed_m_s > 0.0 and math.isfinite(r.metrics.tip_speed_m_s) for r in results)
    # Offset-corrected clipping check must flag both acc (internal -16g shift) and gyro saturation
    assert any(r.acc_clipped and r.gyro_clipped for r in results), results


def test_rejects_wrist_flick_small_motion():
    # Simulate CSV #10: high gyro (~1088 deg/s = 19 rad/s) but low accel & minimal hand speed
    az = ShadowPitchAnalyzer(KinematicsConfig(odr_hz=100.0))
    seq, t = _feed_still(az, 0, 0.0, count=40)
    evs = _feed_synthetic_throw(az, seq, t, acc_val=5.0, gyro_val=19.0, throw_samples=20, post_samples=40)
    assert evs == [], f"Expected wrist-flick motion to be rejected, got {evs}"


def test_ahrs_reset_on_reconnect():
    dec = Wt9011FrameDecoder(Wt9011dclConfig())
    pkt_z_up = bytes([0x55, 0x61]) + struct.pack("<9h", 0, 0, 2048, 0, 0, 0, 0, 0, 0)
    s1 = dec.feed_notification(1.0, pkt_z_up)[0]
    assert s1.quat_wxyz is not None and s1.quat_wxyz[0] > 0.99
    dec.reset_transport_state()
    # After reconnect with sensor flipped upside-down (-Z up), AHRS must re-initialize immediately
    pkt_z_dn = bytes([0x55, 0x61]) + struct.pack("<9h", 0, 0, -2048, 0, 0, 0, 0, 0, 0)
    s2 = dec.feed_notification(2.0, pkt_z_dn)[0]
    assert s2.quat_wxyz is not None
    aw = _mat_vec(_quat_to_rot(s2.quat_wxyz), s2.acc_m_s2)
    assert abs(aw[2] - G) < 0.2 and abs(aw[0]) < 0.2 and abs(aw[1]) < 0.2

