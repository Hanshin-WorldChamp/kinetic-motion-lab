/**
 * Hardware- and transport-agnostic IMU sample contract (1:1 mirror of backend/sensors/base.py).
 * See docs/02_specs.md Section 1.
 */

export type Vec3 = readonly [number, number, number];
export type Quat4 = readonly [number, number, number, number];
export type Mat3 = readonly [Vec3, Vec3, Vec3];
export type QuatSource = "vendor" | "ahrs" | "none";

export const SampleFlags = {
  NONE: 0,
  ACC_CLIPPED: 1 << 0,
  GYRO_CLIPPED: 1 << 1,
  QUAT_INVALID: 1 << 2,
  PARTIAL: 1 << 3,
} as const;

export class SensorDisconnected extends Error {
  constructor(message = "Sensor disconnected unexpectedly.") {
    super(message);
    this.name = "SensorDisconnected";
  }
}

export interface SensorCapabilities {
  readonly maxAccG: number;
  readonly maxGyroDps: number;
  readonly supportedOdrHz: readonly number[];
  readonly hasQuaternion: boolean;
  readonly hasMagnetometer: boolean;
  readonly hasHardwareTimestamp: boolean;
}

export interface SensorStats {
  readonly connected: boolean;
  readonly sensorId: string;
  readonly configuredHz: number;
  readonly effectiveHz: number;
  readonly droppedPackets: number;
}

export interface ImuSample {
  readonly seq: number;
  readonly tHostS: number;
  readonly tSensorS: number | null;
  readonly accMS2: Vec3;
  readonly gyroRadS: Vec3;
  readonly quatWxyz: Quat4 | null;
  readonly quatSource: QuatSource;
  readonly quatValid: boolean;
  readonly magUT: Vec3 | null;
  readonly gapSamples: number;
  readonly flags: number;
}

export interface SensorSource {
  connect(): Promise<void>;
  disconnect(): Promise<void>;
  stream(): AsyncIterable<ImuSample>;
  stats(): SensorStats;
  capabilities(): SensorCapabilities;
}
