"""Hardware- and transport-agnostic IMU sample contract and source interface.

See docs/02_specs.md Section 1 for the normative specification.
No transport-specific types (BLE / UART / UDP) or sensor-specific packet logic
may be introduced into this module.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import AsyncIterator
from dataclasses import dataclass
from enum import IntFlag
from types import TracebackType
from typing import Literal

QuatSource = Literal["vendor", "ahrs", "none"]


class SampleFlags(IntFlag):
    """Per-sample data quality flags assigned exclusively by sensor drivers."""

    NONE = 0
    ACC_CLIPPED = 1 << 0
    GYRO_CLIPPED = 1 << 1
    QUAT_INVALID = 1 << 2
    PARTIAL = 1 << 3


class SensorDisconnected(Exception):
    """Raised by SensorSource.stream() on unexpected transport disconnection."""


@dataclass(frozen=True, slots=True)
class SensorCapabilities:
    """Static capability metadata reported by a sensor driver."""

    max_acc_g: float
    max_gyro_dps: float
    supported_odr_hz: tuple[float, ...]
    has_quaternion: bool
    has_magnetometer: bool
    has_hardware_timestamp: bool


@dataclass(frozen=True, slots=True)
class SensorStats:
    """Runtime connection and reception statistics for a sensor source."""

    connected: bool
    sensor_id: str
    configured_hz: float
    effective_hz: float
    dropped_packets: int


@dataclass(frozen=True, slots=True)
class ImuSample:
    """Single SI-unit IMU sample expressed in Body frame (B).

    Conventions (docs/02_specs.md Section 1.1 - 1.2):
      - acc_m_s2:  specific force in Body frame B [m/s^2]; [0, 0, +g] when static & +Z_B up.
      - gyro_rad_s: angular velocity in Body frame B [rad/s].
      - quat_wxyz: unit quaternion [w, x, y, z] rotating Body (B) -> World (W).
      - t_host_s:  host monotonic clock [s]; gap detection & effective Hz only.
      - gap_samples: estimated dropped samples immediately before this sample (driver-owned).
    """

    seq: int
    t_host_s: float
    t_sensor_s: float | None
    acc_m_s2: tuple[float, float, float]
    gyro_rad_s: tuple[float, float, float]
    quat_wxyz: tuple[float, float, float, float] | None
    quat_source: QuatSource
    quat_valid: bool
    mag_uT: tuple[float, float, float] | None = None
    gap_samples: int = 0
    flags: SampleFlags = SampleFlags.NONE


class SensorSource(ABC):
    """Abstract async sample stream interface independent of transport layer."""

    @abstractmethod
    async def connect(self) -> None:
        """Establish connection and begin receiving data."""

    @abstractmethod
    async def disconnect(self) -> None:
        """Gracefully stop streaming and close the connection."""

    async def __aenter__(self) -> SensorSource:
        await self.connect()
        return self

    async def __aexit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        await self.disconnect()

    @abstractmethod
    def stream(self) -> AsyncIterator[ImuSample]:
        """Yield ImuSample items asynchronously; raise SensorDisconnected on unexpected drop."""

    @abstractmethod
    def stats(self) -> SensorStats:
        """Return current connection and throughput statistics."""

    @abstractmethod
    def capabilities(self) -> SensorCapabilities:
        """Return static capability metadata for this sensor."""
