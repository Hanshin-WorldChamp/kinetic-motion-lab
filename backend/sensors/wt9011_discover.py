#!/usr/bin/env python3
"""WT9011DCL BLE discovery, GATT inspection, raw packet capture, and offline replay.

Standalone Phase 1 tool (does not depend on backend/sensors/base.py).
Uses only Python standard library plus lazy-imported `bleak` for BLE subcommands.

Subcommands:
    scan     Scan nearby BLE devices (macOS CoreBluetooth UUID, name, RSSI, services)
    inspect  Connect and list all GATT services/characteristics (highlights Battery & WitMotion UUIDs)
    capture  Subscribe to Notify, record raw notifications to JSONL, and print live/final stats
    replay   Replay a recorded JSONL file through the exact same stream parser (no BLE needed)
"""

from __future__ import annotations

import argparse
import asyncio
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
import time
from typing import Any

# Physical constants & WT9011DCL nominal scales (see docs/sensors/wt9011dcl.md)
G_M_S2 = 9.80665
ACC_RANGE_G = 16.0
GYRO_RANGE_DPS = 2000.0
CLIP_RAW_THRESHOLD = 32700  # Near int16 full scale (32767 / -32768)

BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
BATTERY_LEVEL_CHAR_UUID = "00002a19-0000-1000-8000-00805f9b34fb"
WITMOTION_NOTIFY_HINTS = ("ffe4",)
WITMOTION_WRITE_HINTS = ("ffe9",)

STD_11B_TYPES = frozenset({0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x5F})
DEFAULT_QUEUE_MAXSIZE = 4096
DEFAULT_GAP_FACTOR = 1.8


def _raw_to_acc_m_s2(raw: int) -> float:
    return (raw / 32768.0) * ACC_RANGE_G * G_M_S2


def _raw_to_gyro_rad_s(raw: int) -> float:
    return (raw / 32768.0) * GYRO_RANGE_DPS * (math.pi / 180.0)


def _quat_to_rot(w: float, x: float, y: float, z: float) -> tuple[tuple[float, float, float], ...]:
    """Convert unit quaternion [w, x, y, z] to 3x3 rotation matrix."""
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def _mat_vec(m: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _mat_t_vec(m: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    )


def _percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * (p / 100.0)
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return sorted_vals[lo]
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (idx - lo)


@dataclass
class StreamStats:
    """Aggregated parsing, rate, saturation, and orientation statistics."""

    expected_hz: float
    notify_count: int = 0
    total_bytes: int = 0
    queue_drops: int = 0
    checksum_errors: int = 0
    unknown_type_bytes: int = 0
    frame_counts: Counter[int] = field(default_factory=Counter)

    assembled_samples: int = 0
    first_host_s: float | None = None
    last_host_s: float | None = None
    prev_sample_host_s: float | None = None
    sample_dt_s: list[float] = field(default_factory=list)
    estimated_dropped_samples: int = 0

    acc_sample_count: int = 0
    acc_sum_m_s2: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    last_acc_raw: tuple[int, int, int] | None = None
    last_gyro_raw: tuple[int, int, int] | None = None
    last_quat_raw: tuple[int, int, int, int] | None = None

    max_abs_acc_raw: int = 0
    max_abs_gyro_raw: int = 0
    acc_clip_count: int = 0
    gyro_clip_count: int = 0

    # Pending flags for 11-byte asynchronous packets (0x51 + 0x52 pairing)
    _pending_acc: bool = False
    _pending_gyro: bool = False

    def record_acc(self, ax: int, ay: int, az: int) -> None:
        self.last_acc_raw = (ax, ay, az)
        self.acc_sample_count += 1
        self.acc_sum_m_s2[0] += _raw_to_acc_m_s2(ax)
        self.acc_sum_m_s2[1] += _raw_to_acc_m_s2(ay)
        self.acc_sum_m_s2[2] += _raw_to_acc_m_s2(az)
        peak = max(abs(ax), abs(ay), abs(az))
        if peak > self.max_abs_acc_raw:
            self.max_abs_acc_raw = peak
        if peak >= CLIP_RAW_THRESHOLD:
            self.acc_clip_count += 1

    def record_gyro(self, gx: int, gy: int, gz: int) -> None:
        self.last_gyro_raw = (gx, gy, gz)
        peak = max(abs(gx), abs(gy), abs(gz))
        if peak > self.max_abs_gyro_raw:
            self.max_abs_gyro_raw = peak
        if peak >= CLIP_RAW_THRESHOLD:
            self.gyro_clip_count += 1

    def record_complete_sample(self, t_host_s: float) -> None:
        self.assembled_samples += 1
        if self.prev_sample_host_s is not None:
            dt = t_host_s - self.prev_sample_host_s
            if dt >= 0.0:
                self.sample_dt_s.append(dt)
                if self.expected_hz > 0.0 and dt > (DEFAULT_GAP_FACTOR / self.expected_hz):
                    missed = max(1, int(round(dt * self.expected_hz)) - 1)
                    self.estimated_dropped_samples += missed
        self.prev_sample_host_s = t_host_s

    def mean_acc_m_s2(self) -> tuple[float, float, float] | None:
        if self.acc_sample_count == 0:
            return None
        n = float(self.acc_sample_count)
        return (self.acc_sum_m_s2[0] / n, self.acc_sum_m_s2[1] / n, self.acc_sum_m_s2[2] / n)

    def elapsed_s(self) -> float:
        if self.first_host_s is None or self.last_host_s is None:
            return 0.0
        return max(0.0, self.last_host_s - self.first_host_s)


class Wt9011StreamParser:
    """Byte-stream parser handling split and coalesced BLE notifications.

    Never assumes 1 notification == 1 frame. Synchronizes on 0x55 header,
    distinguishes 20-byte BLE 5.0 packets (0x61 / 0x71, no checksum) from
    11-byte standard frames (0x50..0x5A / 0x5F, checksum verified).
    """

    def __init__(self, expected_hz: float) -> None:
        self.buf = bytearray()
        self.stats = StreamStats(expected_hz=expected_hz)

    def feed(self, t_host_s: float, chunk: bytes) -> None:
        s = self.stats
        s.notify_count += 1
        s.total_bytes += len(chunk)
        if s.first_host_s is None:
            s.first_host_s = t_host_s
        s.last_host_s = t_host_s

        self.buf.extend(chunk)
        while len(self.buf) >= 2:
            if self.buf[0] != 0x55:
                del self.buf[0]
                continue

            pkt_type = self.buf[1]

            # 20-byte BLE 5.0 combined packet (no checksum)
            if pkt_type == 0x61:
                if len(self.buf) < 20:
                    return
                frame = bytes(self.buf[:20])
                del self.buf[:20]
                s.frame_counts[pkt_type] += 1
                ax, ay, az, gx, gy, gz, _r, _p, _y = struct.unpack_from("<9h", frame, 2)
                s.record_acc(ax, ay, az)
                s.record_gyro(gx, gy, gz)
                s.record_complete_sample(t_host_s)
                continue

            # 20-byte register read response packet (no checksum)
            if pkt_type == 0x71:
                if len(self.buf) < 20:
                    return
                del self.buf[:20]
                s.frame_counts[pkt_type] += 1
                continue

            # Standard 11-byte frame with checksum
            if pkt_type in STD_11B_TYPES:
                if len(self.buf) < 11:
                    return
                frame = bytes(self.buf[:11])
                expected_cs = sum(frame[:10]) & 0xFF
                if frame[10] != expected_cs:
                    s.checksum_errors += 1
                    del self.buf[0]
                    continue
                del self.buf[:11]
                s.frame_counts[pkt_type] += 1

                if pkt_type == 0x51:
                    ax, ay, az, _temp = struct.unpack_from("<4h", frame, 2)
                    s.record_acc(ax, ay, az)
                    s._pending_acc = True
                elif pkt_type == 0x52:
                    gx, gy, gz, _temp = struct.unpack_from("<4h", frame, 2)
                    s.record_gyro(gx, gy, gz)
                    s._pending_gyro = True
                elif pkt_type == 0x59:
                    s.last_quat_raw = struct.unpack_from("<4h", frame, 2)

                if s._pending_acc and s._pending_gyro:
                    s._pending_acc = False
                    s._pending_gyro = False
                    s.record_complete_sample(t_host_s)
                continue

            # Unrecognized packet type byte after 0x55: resync by advancing 1 byte
            s.unknown_type_bytes += 1
            del self.buf[0]


def print_summary(stats: StreamStats, title: str, logfile: Path | None = None) -> None:
    elapsed = stats.elapsed_s()
    notify_hz = (stats.notify_count / elapsed) if elapsed > 0.0 else 0.0
    effective_hz = (stats.assembled_samples / elapsed) if elapsed > 0.0 else 0.0

    print(f"\n=== {title} ===")
    if logfile is not None:
        print(f"Raw log file     : {logfile}")
    print(f"Elapsed          : {elapsed:.2f} s")
    print(f"Configured ODR   : {stats.expected_hz:.1f} Hz")
    print(f"BLE notifications: {stats.notify_count} ({notify_hz:.2f} notify/s, {stats.total_bytes} bytes)")
    print(f"Queue drops      : {stats.queue_drops}")
    print(f"Assembled samples: {stats.assembled_samples} ({effective_hz:.2f} Hz effective)")
    print(f"Estimated gaps   : {stats.estimated_dropped_samples} (dt > {DEFAULT_GAP_FACTOR:.1f} / {stats.expected_hz:.1f} Hz)")
    print(f"Checksum errors  : {stats.checksum_errors} | Unknown type resyncs: {stats.unknown_type_bytes}")

    if stats.frame_counts:
        parts = [f"0x{k:02x}={v}" for k, v in sorted(stats.frame_counts.items())]
        print("Frame counts     : " + ", ".join(parts))
    else:
        print("Frame counts     : (none)")

    if stats.sample_dt_s:
        dts_ms = sorted(dt * 1000.0 for dt in stats.sample_dt_s)
        print(
            "Sample dt (ms)   : "
            f"min={dts_ms[0]:.2f}, median={_percentile(dts_ms, 50):.2f}, "
            f"p95={_percentile(dts_ms, 95):.2f}, max={dts_ms[-1]:.2f}"
        )

    mean_acc = stats.mean_acc_m_s2()
    if mean_acc is not None:
        norm_m_s2 = math.sqrt(sum(c * c for c in mean_acc))
        print(
            "Mean acc (m/s^2) : "
            f"[{mean_acc[0]:+.3f}, {mean_acc[1]:+.3f}, {mean_acc[2]:+.3f}] "
            f"| ||a||={norm_m_s2:.3f} m/s^2 ({norm_m_s2 / G_M_S2:.3f} g)"
        )
    if stats.last_acc_raw is not None:
        ax, ay, az = (_raw_to_acc_m_s2(v) for v in stats.last_acc_raw)
        print(f"Last acc         : raw={stats.last_acc_raw} -> [{ax:+.3f}, {ay:+.3f}, {az:+.3f}] m/s^2")
    if stats.last_gyro_raw is not None:
        gx, gy, gz = (_raw_to_gyro_rad_s(v) for v in stats.last_gyro_raw)
        print(f"Last gyro        : raw={stats.last_gyro_raw} -> [{gx:+.3f}, {gy:+.3f}, {gz:+.3f}] rad/s")

    max_acc_g = (stats.max_abs_acc_raw / 32768.0) * ACC_RANGE_G
    max_gyro_dps = (stats.max_abs_gyro_raw / 32768.0) * GYRO_RANGE_DPS
    print(
        "Saturation check : "
        f"max |acc| raw={stats.max_abs_acc_raw} ({max_acc_g:.2f} g, clipped={stats.acc_clip_count} frames) | "
        f"max |gyro| raw={stats.max_abs_gyro_raw} ({max_gyro_dps:.1f} deg/s, clipped={stats.gyro_clip_count} frames) "
        f"[threshold |raw|>={CLIP_RAW_THRESHOLD}]"
    )

    if stats.last_quat_raw is not None:
        q_raw = stats.last_quat_raw
        qf = tuple(v / 32768.0 for v in q_raw)
        qnorm = math.sqrt(sum(c * c for c in qf))
        print(f"0x59 last quat   : raw={q_raw} | scaled={[round(c, 5) for c in qf]} | norm={qnorm:.5f}")
        if mean_acc is not None and qnorm > 1e-6:
            qn = tuple(c / qnorm for c in qf)
            print("0x59 order check (aim for [0, 0, +9.81] when PCB sits flat with +Z up):")
            for label, (w, x, y, z) in (
                ("wxyz", (qn[0], qn[1], qn[2], qn[3])),
                ("xyzw", (qn[3], qn[0], qn[1], qn[2])),
            ):
                rot = _quat_to_rot(w, x, y, z)
                vf = _mat_vec(rot, mean_acc)
                vt = _mat_t_vec(rot, mean_acc)
                print(
                    f"  {label}: R*a=[{vf[0]:+.2f}, {vf[1]:+.2f}, {vf[2]:+.2f}] | "
                    f"R^T*a=[{vt[0]:+.2f}, {vt[1]:+.2f}, {vt[2]:+.2f}]"
                )
    elif 0x59 not in stats.frame_counts:
        print("0x59 quaternion  : NOT RECEIVED (check register configuration or use AHRS fallback)")


def _import_bleak() -> tuple[Any, Any]:
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError as exc:
        print(
            "ERROR: `bleak` is not installed. Run:\n"
            "  python3 -m venv .venv && source .venv/bin/activate && pip install -r backend/requirements.txt",
            file=sys.stderr,
        )
        raise SystemExit(2) from exc
    return BleakClient, BleakScanner


async def _resolve_device(uuid: str | None, prefix: str, timeout: float) -> Any:
    _, BleakScanner = _import_bleak()
    if uuid:
        print(f"Searching for device UUID: {uuid} (timeout={timeout:.1f}s)...")
        dev = await BleakScanner.find_device_by_address(uuid, timeout=timeout)
        if dev is None:
            raise RuntimeError(f"Device UUID {uuid} not found. Run `scan --all` to check visibility/Bluetooth permission.")
        return dev

    target = prefix.lower()
    print(f"Scanning for device name prefix '{prefix}' (timeout={timeout:.1f}s)...")
    discovered = await BleakScanner.discover(timeout=timeout, return_adv=True)
    matches = []
    for _addr, (dev, adv) in discovered.items():
        name = dev.name or adv.local_name or ""
        if target in name.lower():
            matches.append((dev, adv, name))
    if not matches:
        raise RuntimeError(
            f"No device matching prefix '{prefix}' found. "
            "Check power/LED, macOS Bluetooth permission, or run `scan --all`."
        )
    matches.sort(key=lambda item: item[1].rssi if item[1].rssi is not None else -999, reverse=True)
    dev, adv, name = matches[0]
    print(f"Matched device: {name!r} | UUID={dev.address} | RSSI={adv.rssi} dBm")
    return dev


def _pick_notify_char(services: Any, explicit_uuid: str | None) -> Any:
    if explicit_uuid:
        target = explicit_uuid.lower()
        for svc in services:
            for ch in svc.characteristics:
                if ch.uuid.lower() == target:
                    return ch
        raise RuntimeError(f"Notify characteristic UUID {explicit_uuid} not found on device.")

    candidates = []
    for svc in services:
        if svc.uuid.lower() == BATTERY_SERVICE_UUID:
            continue
        for ch in svc.characteristics:
            if "notify" in ch.properties:
                candidates.append(ch)
    if not candidates:
        raise RuntimeError("No non-battery Notify characteristic found. Run `inspect` to review GATT table.")

    for ch in candidates:
        u = ch.uuid.lower()
        if any(hint in u for hint in WITMOTION_NOTIFY_HINTS):
            return ch
    return candidates[0]


async def cmd_scan(args: argparse.Namespace) -> int:
    _, BleakScanner = _import_bleak()
    print(f"Scanning BLE devices for {args.timeout:.1f} s...")
    discovered = await BleakScanner.discover(timeout=args.timeout, return_adv=True)
    rows = []
    prefix_l = args.prefix.lower()
    for _addr, (dev, adv) in discovered.items():
        name = dev.name or adv.local_name or ""
        if not args.all and prefix_l not in name.lower():
            continue
        rows.append((adv.rssi if adv.rssi is not None else -999, dev.address, name, adv.service_uuids or []))

    rows.sort(key=lambda r: r[0], reverse=True)
    if not rows:
        print(
            f"No matching BLE devices found (prefix={args.prefix!r}).\n"
            "Tips: try `--all`, verify WT9011DCL power/LED, and check macOS System Settings -> "
            "Privacy & Security -> Bluetooth for your terminal app."
        )
        return 1

    print(f"\nFound {len(rows)} device(s):")
    for rssi, uuid, name, svcs in rows:
        svc_str = ", ".join(svcs) if svcs else "-"
        print(f"  RSSI={rssi:>4} dBm | UUID={uuid} | name={name or '(unnamed)'!r} | services={svc_str}")
    return 0


async def cmd_inspect(args: argparse.Namespace) -> int:
    BleakClient, _ = _import_bleak()
    dev = await _resolve_device(args.uuid, args.prefix, args.timeout)
    async with BleakClient(dev, timeout=args.timeout) as client:
        print(f"Connected: {client.is_connected} | UUID={dev.address}")
        has_battery_svc = False
        battery_level: int | None = None
        notify_candidates: list[str] = []
        write_candidates: list[str] = []

        print("\n=== GATT Services / Characteristics ===")
        for svc in client.services:
            if svc.uuid.lower() == BATTERY_SERVICE_UUID:
                has_battery_svc = True
            print(f"[Service] {svc.uuid} ({svc.description})")
            for ch in svc.characteristics:
                props = ",".join(ch.properties)
                print(f"  [Char] {ch.uuid} | props=[{props}] | {ch.description}")
                u = ch.uuid.lower()
                if "notify" in ch.properties and svc.uuid.lower() != BATTERY_SERVICE_UUID:
                    notify_candidates.append(ch.uuid)
                if ("write" in ch.properties or "write-without-response" in ch.properties) and svc.uuid.lower() != BATTERY_SERVICE_UUID:
                    write_candidates.append(ch.uuid)
                if u == BATTERY_LEVEL_CHAR_UUID and "read" in ch.properties:
                    try:
                        val = await client.read_gatt_char(ch.uuid)
                        if val:
                            battery_level = int(val[0])
                    except Exception:
                        pass

        print("\n=== Summary ===")
        print(f"Battery Service (0x180F): {'PRESENT' if has_battery_svc else 'NOT FOUND'}"
              + (f" (level={battery_level}%)" if battery_level is not None else ""))
        print(f"Notify candidates       : {notify_candidates or '(none)'}")
        print(f"Write candidates        : {write_candidates or '(none)'}")
        if notify_candidates:
            preferred = [u for u in notify_candidates if any(h in u.lower() for h in WITMOTION_NOTIFY_HINTS)]
            print(f"Suggested --notify-uuid : {preferred[0] if preferred else notify_candidates[0]}")
        if write_candidates:
            preferred_w = [u for u in write_candidates if any(h in u.lower() for h in WITMOTION_WRITE_HINTS)]
            print(f"Suggested --write-uuid  : {preferred_w[0] if preferred_w else write_candidates[0]}")
    return 0


async def cmd_capture(args: argparse.Namespace) -> int:
    BleakClient, _ = _import_bleak()
    dev = await _resolve_device(args.uuid, args.prefix, args.timeout)

    if args.out:
        out_path = Path(args.out)
    else:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_path = Path("data/raw") / f"wt9011_raw_{ts}.jsonl"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    parser = Wt9011StreamParser(expected_hz=args.expected_hz)
    queue: asyncio.Queue[tuple[float, bytes]] = asyncio.Queue(maxsize=DEFAULT_QUEUE_MAXSIZE)
    disconnected = asyncio.Event()

    def on_disconnect(_client: Any) -> None:
        disconnected.set()
        print("\n[BLE] Device disconnected unexpectedly.", file=sys.stderr)

    def on_notify(_char: Any, data: bytearray) -> None:
        item = (time.monotonic(), bytes(data))
        try:
            queue.put_nowait(item)
        except asyncio.QueueFull:
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
            parser.stats.queue_drops += 1
            try:
                queue.put_nowait(item)
            except asyncio.QueueFull:
                pass

    async with BleakClient(dev, timeout=args.timeout, disconnected_callback=on_disconnect) as client:
        notify_char = _pick_notify_char(client.services, args.notify_uuid)
        print(f"Connected: UUID={dev.address} | notify_uuid={notify_char.uuid}")
        print(f"Recording raw notifications to: {out_path}")

        if args.init_hex:
            if not args.write_uuid:
                raise RuntimeError("--init-hex requires --write-uuid.")
            for raw_hex in args.init_hex:
                payload = bytes.fromhex(raw_hex.replace(" ", ""))
                print(f"Sending init command to {args.write_uuid}: {payload.hex(' ')}")
                await client.write_gatt_char(args.write_uuid, payload, response=False)
                await asyncio.sleep(0.1)

        await client.start_notify(notify_char.uuid, on_notify)
        print(f"Capturing for {args.duration:.1f} s... (Ctrl+C to stop early)")

        start_s = time.monotonic()
        last_report_s = start_s
        try:
            with out_path.open("w", encoding="utf-8") as fp:
                while True:
                    now = time.monotonic()
                    if now - start_s >= args.duration:
                        break
                    if disconnected.is_set() and queue.empty():
                        break
                    try:
                        t_host_s, payload = await asyncio.wait_for(queue.get(), timeout=0.25)
                    except asyncio.TimeoutError:
                        continue
                    fp.write(json.dumps({"t_host_s": t_host_s, "len": len(payload), "hex": payload.hex()}) + "\n")
                    parser.feed(t_host_s, payload)

                    if t_host_s - last_report_s >= 1.0:
                        elapsed = parser.stats.elapsed_s()
                        eff_hz = (parser.stats.assembled_samples / elapsed) if elapsed > 0.0 else 0.0
                        print(
                            f"  [{now - start_s:5.1f}s] notifies={parser.stats.notify_count} "
                            f"samples={parser.stats.assembled_samples} ({eff_hz:.1f} Hz) "
                            f"gaps={parser.stats.estimated_dropped_samples} "
                            f"cs_err={parser.stats.checksum_errors} "
                            f"clip(a/g)={parser.stats.acc_clip_count}/{parser.stats.gyro_clip_count}"
                        )
                        last_report_s = t_host_s
        except KeyboardInterrupt:
            print("\nCapture interrupted by user.")
        finally:
            if client.is_connected:
                try:
                    await client.stop_notify(notify_char.uuid)
                except Exception:
                    pass

    print_summary(parser.stats, "Capture Summary", logfile=out_path)
    return 0


def cmd_replay(args: argparse.Namespace) -> int:
    logfile = Path(args.logfile)
    if not logfile.is_file():
        print(f"ERROR: Log file not found: {logfile}", file=sys.stderr)
        return 1

    parser = Wt9011StreamParser(expected_hz=args.expected_hz)
    with logfile.open("r", encoding="utf-8") as fp:
        for line_no, line in enumerate(fp, start=1):
            stripped = line.strip()
            if not stripped:
                continue
            record = json.loads(stripped)
            try:
                t_host_s = float(record["t_host_s"])
                payload = bytes.fromhex(record["hex"])
            except (KeyError, ValueError) as exc:
                raise RuntimeError(f"Invalid JSONL record at line {line_no}: {exc}") from exc
            parser.feed(t_host_s, payload)

    print_summary(parser.stats, "Offline Replay Summary", logfile=logfile)
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="WT9011DCL BLE discovery, GATT inspection, raw capture, and offline replay tool."
    )
    sub = p.add_subparsers(dest="command", required=True)

    p_scan = sub.add_parser("scan", help="Scan nearby BLE devices")
    p_scan.add_argument("--prefix", default="WT9011", help="Case-insensitive device name prefix (default: WT9011)")
    p_scan.add_argument("--all", action="store_true", help="Show all BLE devices without name filtering")
    p_scan.add_argument("--timeout", type=float, default=10.0, help="Scan timeout in seconds (default: 10.0)")

    p_insp = sub.add_parser("inspect", help="Connect and inspect GATT services/characteristics")
    p_insp.add_argument("--uuid", default=None, help="Optional CoreBluetooth device UUID")
    p_insp.add_argument("--prefix", default="WT9011", help="Device name prefix when --uuid is omitted")
    p_insp.add_argument("--timeout", type=float, default=10.0, help="Connection/scan timeout in seconds")

    p_cap = sub.add_parser("capture", help="Capture raw Notify bytes to JSONL and analyze live")
    p_cap.add_argument("--uuid", default=None, help="Optional CoreBluetooth device UUID")
    p_cap.add_argument("--prefix", default="WT9011", help="Device name prefix when --uuid is omitted")
    p_cap.add_argument("--notify-uuid", default=None, help="Notify Characteristic UUID (auto-selected if omitted)")
    p_cap.add_argument("--write-uuid", default=None, help="Write Characteristic UUID (required for --init-hex)")
    p_cap.add_argument(
        "--init-hex",
        action="append",
        default=[],
        help="Optional hex command bytes to write before starting notify (repeatable)",
    )
    p_cap.add_argument("--duration", type=float, default=60.0, help="Capture duration in seconds (default: 60.0)")
    p_cap.add_argument("--expected-hz", type=float, default=100.0, help="Configured ODR for gap detection (default: 100.0)")
    p_cap.add_argument("--timeout", type=float, default=10.0, help="Connection/scan timeout in seconds")
    p_cap.add_argument("--out", default=None, help="Output JSONL path (default: data/raw/wt9011_raw_<timestamp>.jsonl)")

    p_rep = sub.add_parser("replay", help="Replay a recorded JSONL raw log offline")
    p_rep.add_argument("logfile", help="Path to recorded JSONL file")
    p_rep.add_argument("--expected-hz", type=float, default=100.0, help="Expected ODR for gap detection (default: 100.0)")

    return p


def main() -> int:
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.command == "scan":
        return asyncio.run(cmd_scan(args))
    if args.command == "inspect":
        return asyncio.run(cmd_inspect(args))
    if args.command == "capture":
        return asyncio.run(cmd_capture(args))
    if args.command == "replay":
        return cmd_replay(args)
    parser.error(f"Unknown command: {args.command}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
