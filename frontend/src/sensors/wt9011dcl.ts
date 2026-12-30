/**
 * WT9011DCL / WT901BLE67 stream decoder, 6-DOF Madgwick AHRS, and BLE SensorSource.
 * 1:1 port of backend/sensors/wt9011dcl.py with offset-corrected ACC_CLIPPED detection.
 */

import {
  SampleFlags,
  SensorDisconnected,
} from "./base.ts";
import type {
  ImuSample,
  Mat3,
  Quat4,
  QuatSource,
  SensorCapabilities,
  SensorSource,
  SensorStats,
  Vec3,
} from "./base.ts";
import type { BleNotificationChunk, BleTransport } from "./bleTransport.ts";

export const G_M_S2 = 9.80665;
export const ACC_RANGE_G = 16.0;
export const GYRO_RANGE_DPS = 2000.0;
export const CLIP_RAW_THRESHOLD = 32700;
export const ACC_CLIP_CORRECTED_M_S2 = (ACC_RANGE_G - 0.25) * G_M_S2;

export const WT9011_SERVICE_UUID = "0000ffe5-0000-1000-8000-00805f9a34fb";
export const WT9011_NOTIFY_UUID = "0000ffe4-0000-1000-8000-00805f9a34fb";
export const WT9011_WRITE_UUID = "0000ffe9-0000-1000-8000-00805f9a34fb";

const STD_11B_TYPES = new Set([0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x5f]);

export const IDENTITY_MAT3: Mat3 = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

export const ROT_180_Z: Mat3 = [
  [-1, 0, 0],
  [0, -1, 0],
  [0, 0, 1],
];

export const ROT_180_Y: Mat3 = [
  [-1, 0, 0],
  [0, 1, 0],
  [0, 0, -1],
];

export interface Wt9011dclConfig {
  sensorId: string;
  deviceNamePrefix: string;
  serviceUuid: string;
  notifyUuid: string;
  writeUuid: string;
  odrHz: number;
  framesPerNotify: number;
  gapThresholdFactor: number;
  bleJitterMarginS: number;
  accOffsetMS2: Vec3;
  pcbToBodyRotation: Mat3;
  ahrsEnabled: boolean;
  ahrsBeta: number;
  ahrsAccGateMS2: number;
  vendorQuatOrder: "wxyz" | "xyzw";
}

export function defaultWt9011Config(overrides: Partial<Wt9011dclConfig> = {}): Wt9011dclConfig {
  return {
    sensorId: "wt9011dcl-01",
    deviceNamePrefix: "WT901",
    serviceUuid: WT9011_SERVICE_UUID,
    notifyUuid: WT9011_NOTIFY_UUID,
    writeUuid: WT9011_WRITE_UUID,
    odrHz: 100.0,
    framesPerNotify: 4,
    gapThresholdFactor: 1.8,
    bleJitterMarginS: 0.065,
    accOffsetMS2: [0, 0, 0],
    pcbToBodyRotation: IDENTITY_MAT3,
    ahrsEnabled: true,
    ahrsBeta: 0.1,
    ahrsAccGateMS2: 2.0,
    vendorQuatOrder: "wxyz",
    ...overrides,
  };
}

function rawToAccMS2(raw: number): number {
  return (raw / 32768.0) * ACC_RANGE_G * G_M_S2;
}

function rawToGyroRadS(raw: number): number {
  return (raw / 32768.0) * GYRO_RANGE_DPS * (Math.PI / 180.0);
}

function readInt16LE(bytes: Uint8Array, offset: number): number {
  const v = bytes[offset] | (bytes[offset + 1] << 8);
  return v & 0x8000 ? v - 0x10000 : v;
}

function matVec(m: Mat3, v: Vec3): Vec3 {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

function matMul(a: Mat3, b: Mat3): Mat3 {
  return [
    [
      a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
      a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
      a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
    ],
    [
      a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
      a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
      a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
    ],
    [
      a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
      a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
      a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
    ],
  ];
}

function matTranspose(m: Mat3): Mat3 {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

function quatToRot(q: Quat4): Mat3 {
  const [w, x, y, z] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

function rotToQuat(m: Mat3): Quat4 {
  const trace = m[0][0] + m[1][1] + m[2][2];
  let w: number, x: number, y: number, z: number;
  if (trace > 0) {
    const s = Math.sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (m[2][1] - m[1][2]) / s;
    y = (m[0][2] - m[2][0]) / s;
    z = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const s = Math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0;
    w = (m[2][1] - m[1][2]) / s;
    x = 0.25 * s;
    y = (m[0][1] + m[1][0]) / s;
    z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    const s = Math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0;
    w = (m[0][2] - m[2][0]) / s;
    x = (m[0][1] + m[1][0]) / s;
    y = 0.25 * s;
    z = (m[1][2] + m[2][1]) / s;
  } else {
    const s = Math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0;
    w = (m[1][0] - m[0][1]) / s;
    x = (m[0][2] + m[2][0]) / s;
    y = (m[1][2] + m[2][1]) / s;
    z = 0.25 * s;
  }
  const n = Math.hypot(w, x, y, z);
  return [w / n, x / n, y / n, z / n];
}

function normalizeQuat(q: Quat4): Quat4 | null {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-6 || !Number.isFinite(n)) return null;
  const inv = 1.0 / n;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

class MadgwickAhrs {
  private readonly dt: number;
  private readonly beta: number;
  private readonly accGate: number;
  private q: Quat4 | null = null;

  constructor(dtS: number, beta: number, accGateMS2: number) {
    this.dt = dtS;
    this.beta = beta;
    this.accGate = accGateMS2;
  }

  private initFromAcc(accB: Vec3): Quat4 | null {
    const norm = Math.hypot(accB[0], accB[1], accB[2]);
    if (norm < 1e-6) return null;
    const ux = accB[0] / norm;
    const uy = accB[1] / norm;
    const uz = accB[2] / norm;
    if (uz < -0.999999) {
      this.q = [0, 1, 0, 0];
      return this.q;
    }
    const qn = normalizeQuat([1 + uz, uy, -ux, 0]);
    if (!qn) return null;
    this.q = qn;
    return qn;
  }

  update(accB: Vec3, gyroB: Vec3): Quat4 | null {
    if (!this.q) return this.initFromAcc(accB);
    const [qw, qx, qy, qz] = this.q;
    const [gx, gy, gz] = gyroB;

    let qDotW = 0.5 * (-qx * gx - qy * gy - qz * gz);
    let qDotX = 0.5 * (qw * gx + qy * gz - qz * gy);
    let qDotY = 0.5 * (qw * gy - qx * gz + qz * gx);
    let qDotZ = 0.5 * (qw * gz + qx * gy - qy * gx);

    const aNorm = Math.hypot(accB[0], accB[1], accB[2]);
    if (aNorm > 1e-6 && Math.abs(aNorm - G_M_S2) <= this.accGate) {
      const ax = accB[0] / aNorm;
      const ay = accB[1] / aNorm;
      const az = accB[2] / aNorm;
      const fx = 2 * (qx * qz - qw * qy) - ax;
      const fy = 2 * (qw * qx + qy * qz) - ay;
      const fz = 1 - 2 * (qx * qx + qy * qy) - az;

      const sw = -2 * qy * fx + 2 * qx * fy;
      const sx = 2 * qz * fx + 2 * qw * fy - 4 * qx * fz;
      const sy = -2 * qw * fx + 2 * qz * fy - 4 * qy * fz;
      const sz = 2 * qx * fx + 2 * qy * fy;

      const sNorm = Math.hypot(sw, sx, sy, sz);
      if (sNorm > 1e-9) {
        const invS = this.beta / sNorm;
        qDotW -= sw * invS;
        qDotX -= sx * invS;
        qDotY -= sy * invS;
        qDotZ -= sz * invS;
      }
    }

    let qNext = normalizeQuat([
      qw + qDotW * this.dt,
      qx + qDotX * this.dt,
      qy + qDotY * this.dt,
      qz + qDotZ * this.dt,
    ]);
    if (!qNext) return null;

    if (qw * qNext[0] + qx * qNext[1] + qy * qNext[2] + qz * qNext[3] < 0) {
      qNext = [-qNext[0], -qNext[1], -qNext[2], -qNext[3]];
    }
    this.q = qNext;
    return qNext;
  }

  reset(): void {
    this.q = null;
  }
}

export class Wt9011FrameDecoder {
  private cfg: Wt9011dclConfig;
  private buf: number[] = [];
  private rotPcbToB: Mat3;
  private rotBToPcb: Mat3;
  private ahrs: MadgwickAhrs | null;

  private seq = 0;
  private prevNotifyS: number | null = null;
  private firstSampleS: number | null = null;
  private lastSampleS: number | null = null;
  private rateWindow: Array<[number, number]> = [];
  private readonly rateWindowS = 5.0;

  droppedPackets = 0;
  checksumErrors = 0;
  emittedSamples = 0;

  private pendingAcc: [number, number, number] | null = null;
  private pendingGyro: [number, number, number] | null = null;
  private lastVendorQuatRaw: [number, number, number, number] | null = null;
  private prevVendorQuat: Quat4 | null = null;

  // Optional raw PCB acc listener (used for 1-tap flat stationary calibration)
  onRawAccPcb: ((accRawSi: Vec3) => void) | null = null;

  constructor(config: Wt9011dclConfig) {
    this.cfg = config;
    this.rotPcbToB = config.pcbToBodyRotation;
    this.rotBToPcb = matTranspose(config.pcbToBodyRotation);
    this.ahrs = config.ahrsEnabled ? new MadgwickAhrs(1.0 / config.odrHz, config.ahrsBeta, config.ahrsAccGateMS2) : null;
  }

  updateConfig(partial: Partial<Wt9011dclConfig>): void {
    const rotChanged = partial.pcbToBodyRotation !== undefined;
    this.cfg = { ...this.cfg, ...partial };
    if (rotChanged) {
      this.rotPcbToB = this.cfg.pcbToBodyRotation;
      this.rotBToPcb = matTranspose(this.rotPcbToB);
      this.ahrs?.reset();
    }
  }

  resetTransportState(): void {
    this.buf = [];
    this.prevNotifyS = null;
    this.pendingAcc = null;
    this.pendingGyro = null;
    this.lastVendorQuatRaw = null;
    this.prevVendorQuat = null;
    this.rateWindow = [];
    this.firstSampleS = null;
    this.lastSampleS = null;
    this.ahrs?.reset();
  }

  private transformVendorQuat(raw: [number, number, number, number]): Quat4 | null {
    const s: Quat4 = [raw[0] / 32768.0, raw[1] / 32768.0, raw[2] / 32768.0, raw[3] / 32768.0];
    const qPcbW =
      this.cfg.vendorQuatOrder === "xyzw" ? normalizeQuat([s[3], s[0], s[1], s[2]]) : normalizeQuat(s);
    if (!qPcbW) return null;
    let qBW = rotToQuat(matMul(quatToRot(qPcbW), this.rotBToPcb));
    if (this.prevVendorQuat) {
      const p = this.prevVendorQuat;
      if (p[0] * qBW[0] + p[1] * qBW[1] + p[2] * qBW[2] + p[3] * qBW[3] < 0) {
        qBW = [-qBW[0], -qBW[1], -qBW[2], -qBW[3]];
      }
    }
    this.prevVendorQuat = qBW;
    return qBW;
  }

  private buildSample(
    tHostS: number,
    accRaw: [number, number, number],
    gyroRaw: [number, number, number],
    vendorQuatRaw: [number, number, number, number] | null,
  ): ImuSample {
    let flags: number = SampleFlags.NONE;
    if (Math.max(Math.abs(accRaw[0]), Math.abs(accRaw[1]), Math.abs(accRaw[2])) >= CLIP_RAW_THRESHOLD) {
      flags |= SampleFlags.ACC_CLIPPED;
    }
    if (Math.max(Math.abs(gyroRaw[0]), Math.abs(gyroRaw[1]), Math.abs(gyroRaw[2])) >= CLIP_RAW_THRESHOLD) {
      flags |= SampleFlags.GYRO_CLIPPED;
    }

    const accRawSi: Vec3 = [rawToAccMS2(accRaw[0]), rawToAccMS2(accRaw[1]), rawToAccMS2(accRaw[2])];
    if (this.onRawAccPcb) this.onRawAccPcb(accRawSi);

    const [bx, by, bz] = this.cfg.accOffsetMS2;
    const accPcb: Vec3 = [accRawSi[0] - bx, accRawSi[1] - by, accRawSi[2] - bz];
    if (Math.max(Math.abs(accPcb[0]), Math.abs(accPcb[1]), Math.abs(accPcb[2])) >= ACC_CLIP_CORRECTED_M_S2) {
      flags |= SampleFlags.ACC_CLIPPED;
    }

    const gyroPcb: Vec3 = [rawToGyroRadS(gyroRaw[0]), rawToGyroRadS(gyroRaw[1]), rawToGyroRadS(gyroRaw[2])];
    const accB = matVec(this.rotPcbToB, accPcb);
    const gyroB = matVec(this.rotPcbToB, gyroPcb);

    let quatWxyz: Quat4 | null = null;
    let quatSource: QuatSource = "none";
    let quatValid = false;

    if (vendorQuatRaw) {
      const qv = this.transformVendorQuat(vendorQuatRaw);
      if (qv) {
        quatWxyz = qv;
        quatSource = "vendor";
        quatValid = true;
      }
    } else if (this.ahrs) {
      const qa = this.ahrs.update(accB, gyroB);
      if (qa) {
        quatWxyz = qa;
        quatSource = "ahrs";
        quatValid = true;
      }
    }

    if (!quatValid) {
      flags |= SampleFlags.QUAT_INVALID;
    }

    const sample: ImuSample = {
      seq: this.seq,
      tHostS,
      tSensorS: null,
      accMS2: accB,
      gyroRadS: gyroB,
      quatWxyz,
      quatSource,
      quatValid,
      magUT: null,
      gapSamples: 0,
      flags,
    };

    this.seq += 1;
    this.emittedSamples += 1;
    if (this.firstSampleS === null) this.firstSampleS = tHostS;
    this.lastSampleS = tHostS;
    this.rateWindow.push([tHostS, this.seq]);
    const cutoff = tHostS - this.rateWindowS;
    while (this.rateWindow.length > 1 && this.rateWindow[0][0] < cutoff) {
      this.rateWindow.shift();
    }
    return sample;
  }

  feedNotification(tHostS: number, chunk: Uint8Array): ImuSample[] {
    for (let i = 0; i < chunk.length; i++) {
      this.buf.push(chunk[i]);
    }
    const samples: ImuSample[] = [];
    let idx = 0;

    while (this.buf.length - idx >= 2) {
      if (this.buf[idx] !== 0x55) {
        idx += 1;
        continue;
      }
      const pktType = this.buf[idx + 1];

      if (pktType === 0x61) {
        if (this.buf.length - idx < 20) break;
        const frame = Uint8Array.from(this.buf.slice(idx, idx + 20));
        idx += 20;
        const ax = readInt16LE(frame, 2);
        const ay = readInt16LE(frame, 4);
        const az = readInt16LE(frame, 6);
        const gx = readInt16LE(frame, 8);
        const gy = readInt16LE(frame, 10);
        const gz = readInt16LE(frame, 12);
        samples.push(this.buildSample(tHostS, [ax, ay, az], [gx, gy, gz], null));
        continue;
      }

      if (pktType === 0x71) {
        if (this.buf.length - idx < 20) break;
        idx += 20;
        continue;
      }

      if (STD_11B_TYPES.has(pktType)) {
        if (this.buf.length - idx < 11) break;
        let sum = 0;
        for (let j = 0; j < 10; j++) sum += this.buf[idx + j];
        if ((sum & 0xff) !== this.buf[idx + 10]) {
          this.checksumErrors += 1;
          idx += 1;
          continue;
        }
        const frame = Uint8Array.from(this.buf.slice(idx, idx + 11));
        idx += 11;
        if (pktType === 0x51) {
          this.pendingAcc = [readInt16LE(frame, 2), readInt16LE(frame, 4), readInt16LE(frame, 6)];
        } else if (pktType === 0x52) {
          this.pendingGyro = [readInt16LE(frame, 2), readInt16LE(frame, 4), readInt16LE(frame, 6)];
        } else if (pktType === 0x59) {
          this.lastVendorQuatRaw = [
            readInt16LE(frame, 2),
            readInt16LE(frame, 4),
            readInt16LE(frame, 6),
            readInt16LE(frame, 8),
          ];
        }
        if (this.pendingAcc && this.pendingGyro) {
          const acc = this.pendingAcc;
          const gyro = this.pendingGyro;
          this.pendingAcc = null;
          this.pendingGyro = null;
          samples.push(this.buildSample(tHostS, acc, gyro, this.lastVendorQuatRaw));
        }
        continue;
      }

      idx += 1;
    }

    if (idx > 0) {
      this.buf = this.buf.slice(idx);
    }

    if (samples.length > 0) {
      if (this.prevNotifyS !== null) {
        const dtNotify = tHostS - this.prevNotifyS;
        const batchFrames = Math.max(samples.length, this.cfg.framesPerNotify);
        const batchPeriod = batchFrames / this.cfg.odrHz;
        const threshold = Math.max(
          batchPeriod * this.cfg.gapThresholdFactor,
          batchPeriod + this.cfg.bleJitterMarginS,
        );
        if (dtNotify > threshold) {
          const missed = Math.max(1, Math.round(dtNotify * this.cfg.odrHz) - samples.length);
          this.droppedPackets += missed;
          samples[0] = { ...samples[0], gapSamples: missed };
        }
      }
      this.prevNotifyS = tHostS;
    }
    return samples;
  }

  effectiveHz(): number {
    if (this.rateWindow.length >= 2) {
      const [t0, seq0] = this.rateWindow[0];
      const [t1, seq1] = this.rateWindow[this.rateWindow.length - 1];
      const dt = t1 - t0;
      if (dt >= 0.5) return (seq1 - seq0) / dt;
    }
    if (this.firstSampleS === null || this.lastSampleS === null) return 0;
    const elapsed = this.lastSampleS - this.firstSampleS;
    return elapsed > 0 ? this.emittedSamples / elapsed : 0;
  }
}

export class Wt9011WebBleSensor implements SensorSource {
  private readonly transport: BleTransport;
  private readonly cfg: Wt9011dclConfig;
  private readonly decoder: Wt9011FrameDecoder;
  private connected = false;
  private unexpectedDisconnect = false;
  private queue: Array<BleNotificationChunk | null> = [];
  private waiter: ((value: BleNotificationChunk | null) => void) | null = null;
  private readonly maxQueueSize = 4096;
  private queueDrops = 0;

  constructor(transport: BleTransport, config: Wt9011dclConfig) {
    this.transport = transport;
    this.cfg = config;
    this.decoder = new Wt9011FrameDecoder(config);
  }

  updateConfig(partial: Partial<Wt9011dclConfig>): void {
    this.decoder.updateConfig(partial);
  }

  setRawAccListener(fn: ((accRawSi: Vec3) => void) | null): void {
    this.decoder.onRawAccPcb = fn;
  }

  capabilities(): SensorCapabilities {
    return {
      maxAccG: ACC_RANGE_G,
      maxGyroDps: GYRO_RANGE_DPS,
      supportedOdrHz: [10, 20, 50, 100, 200],
      hasQuaternion: this.cfg.ahrsEnabled,
      hasMagnetometer: false,
      hasHardwareTimestamp: false,
    };
  }

  stats(): SensorStats {
    return {
      connected: this.connected,
      sensorId: this.connected ? this.transport.deviceName : this.cfg.sensorId,
      configuredHz: this.cfg.odrHz,
      effectiveHz: this.decoder.effectiveHz(),
      droppedPackets: this.decoder.droppedPackets + this.queueDrops,
    };
  }

  private pushChunk(chunk: BleNotificationChunk | null): void {
    if (this.waiter) {
      const resolve = this.waiter;
      this.waiter = null;
      resolve(chunk);
      return;
    }
    if (chunk !== null && this.queue.length >= this.maxQueueSize) {
      this.queue.shift();
      this.queueDrops += 1;
    }
    this.queue.push(chunk);
  }

  private nextChunk(): Promise<BleNotificationChunk | null> {
    if (this.queue.length > 0) {
      return Promise.resolve(this.queue.shift() ?? null);
    }
    return new Promise((resolve) => {
      this.waiter = resolve;
    });
  }

  async connect(): Promise<void> {
    this.queue = [];
    this.waiter = null;
    this.unexpectedDisconnect = false;
    this.decoder.resetTransportState();

    await this.transport.connect(
      {
        namePrefix: this.cfg.deviceNamePrefix,
        serviceUuid: this.cfg.serviceUuid,
        notifyUuid: this.cfg.notifyUuid,
        writeUuid: this.cfg.writeUuid,
      },
      (chunk) => this.pushChunk(chunk),
      () => {
        this.connected = false;
        this.unexpectedDisconnect = true;
        this.pushChunk(null);
      },
    );
    this.connected = true;
  }

  async disconnect(): Promise<void> {
    this.connected = false;
    await this.transport.disconnect();
    this.pushChunk(null);
  }

  async *stream(): AsyncIterable<ImuSample> {
    while (true) {
      const chunk = await this.nextChunk();
      if (chunk === null) {
        if (this.unexpectedDisconnect) {
          throw new SensorDisconnected(`${this.transport.deviceName} disconnected unexpectedly.`);
        }
        return;
      }
      const samples = this.decoder.feedNotification(chunk.tHostS, chunk.bytes);
      for (const sample of samples) {
        yield sample;
      }
    }
  }
}
