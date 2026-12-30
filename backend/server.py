"""WebSocket streaming server for Kinetic Motion Lab.

Enforces the SI -> display-unit serialization boundary defined in docs/02_specs.md Section 3:
  - schema_version: 1
  - message types: "status" and "pitch_result" only
  - m/s -> km/h (* 3.6), rad/s -> deg/s, rad -> deg, m/s^2 -> g (/ gravity)
"""

from __future__ import annotations

import argparse
import asyncio
from collections.abc import AsyncIterator, Callable
import json
import math
from pathlib import Path
import time
from typing import Any

from backend.kinematics import (
    DEFAULT_GRAVITY_M_S2,
    KinematicsConfig,
    PitchDiscard,
    PitchResultSi,
    ShadowPitchAnalyzer,
)
from backend.sensors.base import (
    ImuSample,
    SensorCapabilities,
    SensorDisconnected,
    SensorSource,
    SensorStats,
)
from backend.sensors.wt9011dcl import (
    ACC_RANGE_G,
    GYRO_RANGE_DPS,
    Wt9011dclConfig,
    Wt9011dclSensor,
    Wt9011FrameDecoder,
)

SCHEMA_VERSION = 1


# ---------------------------------------------------------------------------
# Serialization boundary (SI -> UI display units)
# ---------------------------------------------------------------------------

def serialize_status(
    stats: SensorStats,
    last_discard_reason: str | None = None,
    timestamp: float | None = None,
) -> dict[str, Any]:
    """Serialize SensorStats into schema_version=1 `status` payload."""
    return {
        "schema_version": SCHEMA_VERSION,
        "type": "status",
        "timestamp": round(time.time() if timestamp is None else timestamp, 3),
        "connected": bool(stats.connected),
        "sensor_id": stats.sensor_id,
        "configured_hz": round(stats.configured_hz, 2),
        "effective_hz": round(stats.effective_hz, 2),
        "dropped_packets": int(stats.dropped_packets),
        "last_discard_reason": last_discard_reason,
    }


def serialize_pitch_result(
    result: PitchResultSi,
    gravity_m_s2: float = DEFAULT_GRAVITY_M_S2,
    timestamp: float | None = None,
) -> dict[str, Any]:
    """Serialize SI PitchResultSi into schema_version=1 `pitch_result` payload."""
    m = result.metrics
    wf = result.waveform
    rad_to_deg = 180.0 / math.pi
    return {
        "schema_version": SCHEMA_VERSION,
        "type": "pitch_result",
        "pitch_id": result.pitch_id,
        "timestamp": round(time.time() if timestamp is None else timestamp, 3),
        "sample_rate_hz": round(result.sample_rate_hz, 2),
        "metrics": {
            "hand_speed_kmh": round(m.hand_speed_m_s * 3.6, 2),
            "tip_speed_kmh": round(m.tip_speed_m_s * 3.6, 2),
            "peak_gyro_dps": round(m.peak_gyro_rad_s * rad_to_deg, 1),
            "arm_angle_deg": round(m.arm_angle_rad * rad_to_deg, 1),
        },
        "release_vector_world": [round(c, 4) for c in m.release_vector_world],
        "quality": {
            "acc_clipped": bool(result.acc_clipped),
            "gyro_clipped": bool(result.gyro_clipped),
        },
        "waveform": {
            "t_s": [round(t, 4) for t in wf.t_s],
            "acc_norm_g": [round(a / gravity_m_s2, 3) for a in wf.acc_norm_m_s2],
            "gyro_norm_dps": [round(g * rad_to_deg, 1) for g in wf.gyro_norm_rad_s],
        },
    }


# ---------------------------------------------------------------------------
# Offline JSONL replay SensorSource (for UI / integration testing without BLE)
# ---------------------------------------------------------------------------

class JsonlReplaySensor(SensorSource):
    """Replays recorded raw WT9011 JSONL logs through Wt9011FrameDecoder."""

    def __init__(
        self,
        logfile: str | Path,
        config: Wt9011dclConfig,
        speed: float = 1.0,
    ) -> None:
        self._path = Path(logfile)
        self._cfg = config
        self._speed = speed
        self._decoder = Wt9011FrameDecoder(config)
        self._connected = False

    def capabilities(self) -> SensorCapabilities:
        return SensorCapabilities(
            max_acc_g=ACC_RANGE_G,
            max_gyro_dps=GYRO_RANGE_DPS,
            supported_odr_hz=(self._cfg.odr_hz,),
            has_quaternion=self._cfg.ahrs_enabled,
            has_magnetometer=False,
            has_hardware_timestamp=False,
        )

    def stats(self) -> SensorStats:
        return SensorStats(
            connected=self._connected,
            sensor_id=f"{self._cfg.sensor_id}-replay",
            configured_hz=self._cfg.odr_hz,
            effective_hz=self._decoder.effective_hz(),
            dropped_packets=self._decoder.dropped_packets,
        )

    async def connect(self) -> None:
        if not self._path.is_file():
            raise FileNotFoundError(f"Replay JSONL log not found: {self._path}")
        self._decoder = Wt9011FrameDecoder(self._cfg)
        self._connected = True

    async def disconnect(self) -> None:
        self._connected = False

    async def stream(self) -> AsyncIterator[ImuSample]:
        prev_t: float | None = None
        with self._path.open("r", encoding="utf-8") as fp:
            for line in fp:
                if not self._connected:
                    return
                stripped = line.strip()
                if not stripped:
                    continue
                rec = json.loads(stripped)
                t_host_s = float(rec["t_host_s"])
                if self._speed > 0.0 and prev_t is not None:
                    dt = t_host_s - prev_t
                    if dt > 0.0:
                        await asyncio.sleep(dt / self._speed)
                prev_t = t_host_s
                payload = bytes.fromhex(rec["hex"])
                for sample in self._decoder.feed_notification(t_host_s, payload):
                    yield sample


# ---------------------------------------------------------------------------
# WebSocket Server
# ---------------------------------------------------------------------------

class KineticMotionServer:
    """Async WebSocket server broadcasting `status` and `pitch_result` messages."""

    def __init__(
        self,
        sensor_factory: Callable[[], SensorSource],
        kinematics_cfg: KinematicsConfig,
        host: str = "127.0.0.1",
        port: int = 8765,
        status_interval_s: float = 1.0,
        reconnect_delay_s: float = 2.0,
        is_replay: bool = False,
    ) -> None:
        self._sensor_factory = sensor_factory
        self._kin_cfg = kinematics_cfg
        self._host = host
        self._port = port
        self._status_interval_s = status_interval_s
        self._reconnect_delay_s = reconnect_delay_s
        self._is_replay = is_replay

        self._clients: set[Any] = set()
        self._sensor: SensorSource | None = None
        self._analyzer = ShadowPitchAnalyzer(kinematics_cfg)
        self._last_discard_reason: str | None = None
        self._stop_event = asyncio.Event()

    def _current_status_payload(self) -> dict[str, Any]:
        if self._sensor is not None:
            st = self._sensor.stats()
        else:
            st = SensorStats(
                connected=False,
                sensor_id="disconnected",
                configured_hz=self._kin_cfg.odr_hz,
                effective_hz=0.0,
                dropped_packets=0,
            )
        return serialize_status(st, last_discard_reason=self._last_discard_reason)

    async def _broadcast(self, message: dict[str, Any]) -> None:
        if not self._clients:
            return
        raw = json.dumps(message, separators=(",", ":"))
        dead: list[Any] = []
        for ws in list(self._clients):
            try:
                await ws.send(raw)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self._clients.discard(ws)

    async def _handle_client(self, websocket: Any) -> None:
        self._clients.add(websocket)
        try:
            await websocket.send(json.dumps(self._current_status_payload(), separators=(",", ":")))
            async for _ in websocket:
                # MVP is server -> client unidirectional stream
                pass
        finally:
            self._clients.discard(websocket)

    async def _status_loop(self) -> None:
        while not self._stop_event.is_set():
            await self._broadcast(self._current_status_payload())
            try:
                await asyncio.wait_for(self._stop_event.wait(), timeout=self._status_interval_s)
            except asyncio.TimeoutError:
                pass

    async def _sensor_loop(self) -> None:
        while not self._stop_event.is_set():
            sensor = self._sensor_factory()
            self._sensor = sensor
            self._analyzer.reset()
            try:
                async with sensor:
                    await self._broadcast(self._current_status_payload())
                    async for sample in sensor.stream():
                        if self._stop_event.is_set():
                            return
                        event = self._analyzer.process(sample)
                        if isinstance(event, PitchResultSi):
                            self._last_discard_reason = None
                            payload = serialize_pitch_result(event, gravity_m_s2=self._kin_cfg.gravity_m_s2)
                            print(
                                f"[PITCH] {event.pitch_id} hand={payload['metrics']['hand_speed_kmh']} km/h "
                                f"tip={payload['metrics']['tip_speed_kmh']} km/h "
                                f"gyro={payload['metrics']['peak_gyro_dps']} deg/s "
                                f"arm={payload['metrics']['arm_angle_deg']} deg"
                            )
                            await self._broadcast(payload)
                        elif isinstance(event, PitchDiscard):
                            self._last_discard_reason = event.reason
                            print(f"[DISCARD] reason={event.reason} ({event.details})")
                            await self._broadcast(self._current_status_payload())
                if self._is_replay:
                    print("[REPLAY] Finished replaying log file.")
                    await self._broadcast(self._current_status_payload())
                    self._stop_event.set()
                    return
            except SensorDisconnected as exc:
                print(f"[SENSOR] Disconnected: {exc}. Reconnecting in {self._reconnect_delay_s:.1f} s...")
                await self._broadcast(self._current_status_payload())
            except Exception as exc:
                print(f"[SENSOR] Error: {exc}. Retrying in {self._reconnect_delay_s:.1f} s...")
                await self._broadcast(self._current_status_payload())

            if self._is_replay:
                self._stop_event.set()
                return
            try:
                await asyncio.wait_for(self._stop_event.wait(), timeout=self._reconnect_delay_s)
            except asyncio.TimeoutError:
                pass

    async def serve(self) -> None:
        try:
            import websockets
        except ImportError as exc:
            raise RuntimeError(
                "websockets is required to run backend/server.py (`pip install websockets>=12.0`)."
            ) from exc

        async with websockets.serve(self._handle_client, self._host, self._port):
            print(f"[SERVER] Listening on ws://{self._host}:{self._port} (schema_version={SCHEMA_VERSION})")
            sensor_task = asyncio.create_task(self._sensor_loop())
            status_task = asyncio.create_task(self._status_loop())
            try:
                await self._stop_event.wait()
            except KeyboardInterrupt:
                self._stop_event.set()
            finally:
                sensor_task.cancel()
                status_task.cancel()
                await asyncio.gather(sensor_task, status_task, return_exceptions=True)


def _load_server_settings(default_path: Path, local_path: str | None) -> tuple[str, int, float]:
    host, port, interval = "127.0.0.1", 8765, 1.0
    try:
        import yaml
    except ImportError:
        return host, port, interval
    if not default_path.is_file():
        return host, port, interval
    cfg = yaml.safe_load(default_path.read_text(encoding="utf-8")) or {}
    if local_path:
        lp = Path(local_path)
        if lp.is_file():
            override = yaml.safe_load(lp.read_text(encoding="utf-8")) or {}
            if isinstance(override.get("server"), dict):
                cfg.setdefault("server", {}).update(override["server"])
    srv = cfg.get("server", {}) or {}
    return (
        str(srv.get("host", host)),
        int(srv.get("port", port)),
        float(srv.get("status_interval_s", interval)),
    )


def main() -> int:
    p = argparse.ArgumentParser(description="Kinetic Motion Lab WebSocket server")
    p.add_argument("--config", default="config/default.yaml", help="Default YAML config path")
    p.add_argument("--local-config", default="config/local.yaml", help="Optional local override YAML path")
    p.add_argument("--host", default=None, help="Bind host override")
    p.add_argument("--port", type=int, default=None, help="Bind port override")
    p.add_argument("--replay", default=None, help="Replay a recorded JSONL raw log instead of live BLE")
    p.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier (0 = max speed)")
    args = p.parse_args()

    default_path = Path(args.config)
    local_path = args.local_config if Path(args.local_config).is_file() else None
    sensor_cfg = Wt9011dclConfig.from_yaml_files(default_path, local_path)
    kin_cfg = KinematicsConfig.from_yaml_files(default_path, local_path)
    host, port, status_interval_s = _load_server_settings(default_path, local_path)
    if args.host:
        host = args.host
    if args.port:
        port = args.port

    if args.replay:
        replay_path = args.replay
        factory: Callable[[], SensorSource] = lambda: JsonlReplaySensor(replay_path, sensor_cfg, speed=args.speed)
        is_replay = True
    else:
        factory = lambda: Wt9011dclSensor(sensor_cfg)
        is_replay = False

    server = KineticMotionServer(
        sensor_factory=factory,
        kinematics_cfg=kin_cfg,
        host=host,
        port=port,
        status_interval_s=status_interval_s,
        is_replay=is_replay,
    )
    try:
        asyncio.run(server.serve())
    except KeyboardInterrupt:
        print("\n[SERVER] Shutting down.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
