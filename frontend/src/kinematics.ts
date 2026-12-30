/**
 * Hardware-agnostic SI-unit kinematics engine (1:1 port of backend/kinematics.py).
 * See docs/02_specs.md Section 2.
 */

import { SampleFlags } from "./sensors/base.ts";
import type { ImuSample, Mat3, Quat4, Vec3 } from "./sensors/base.ts";

export type DiscardReason = "packet_gap" | "rate_mismatch" | "saturated" | "quat_invalid";

export const DEFAULT_GRAVITY_M_S2 = 9.80665;
export const IDENTITY_QUAT: Quat4 = [1, 0, 0, 0];
export const ZERO_VEC3: Vec3 = [0, 0, 0];

export function vecNorm(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2]);
}

export function vecDot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function vecCross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

export function quatNormalize(q: Quat4): Quat4 | null {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-6 || !Number.isFinite(n)) return null;
  const inv = 1.0 / n;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

export function quatMul(q1: Quat4, q2: Quat4): Quat4 {
  const [w1, x1, y1, z1] = q1;
  const [w2, x2, y2, z2] = q2;
  return [
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  ];
}

export function quatToRot(q: Quat4): Mat3 {
  const [w, x, y, z] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

export function rotateVec(q: Quat4, v: Vec3): Vec3 {
  const r = quatToRot(q);
  return [
    r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
    r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
    r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
  ];
}

export function quatShortestArc(u: Vec3, v: Vec3): Quat4 {
  const un = vecNorm(u);
  const vn = vecNorm(v);
  if (un < 1e-9 || vn < 1e-9) return IDENTITY_QUAT;
  const ua: Vec3 = [u[0] / un, u[1] / un, u[2] / un];
  const va: Vec3 = [v[0] / vn, v[1] / vn, v[2] / vn];
  const dot = vecDot(ua, va);
  if (dot > 0.999999) return IDENTITY_QUAT;
  if (dot < -0.999999) {
    const ref: Vec3 = Math.abs(ua[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const axis = vecCross(ua, ref);
    const an = vecNorm(axis);
    return [0, axis[0] / an, axis[1] / an, axis[2] / an];
  }
  const c = vecCross(ua, va);
  return quatNormalize([1 + dot, c[0], c[1], c[2]]) ?? IDENTITY_QUAT;
}

export function removeGravity(
  accB: Vec3,
  quatWxyz: Quat4,
  gravityMS2 = DEFAULT_GRAVITY_M_S2,
  biasW: Vec3 = ZERO_VEC3,
  tiltCorrQ: Quat4 = IDENTITY_QUAT,
): Vec3 {
  const qCorr = quatNormalize(quatMul(tiltCorrQ, quatWxyz));
  if (!qCorr) return ZERO_VEC3;
  const aW = rotateVec(qCorr, accB);
  return [aW[0] - biasW[0], aW[1] - biasW[1], aW[2] - gravityMS2 - biasW[2]];
}

export function trapezoidIntegrate(accLinList: Vec3[], dtS: number, v0: Vec3 = ZERO_VEC3): Vec3[] {
  if (accLinList.length === 0) return [];
  const velocities: Vec3[] = [v0];
  let [vx, vy, vz] = v0;
  const halfDt = 0.5 * dtS;
  for (let i = 1; i < accLinList.length; i++) {
    const a0 = accLinList[i - 1];
    const a1 = accLinList[i];
    vx += (a0[0] + a1[0]) * halfDt;
    vy += (a0[1] + a1[1]) * halfDt;
    vz += (a0[2] + a1[2]) * halfDt;
    velocities.push([vx, vy, vz]);
  }
  return velocities;
}

export function computeTipVelocityWorld(vSensorW: Vec3, omegaB: Vec3, rHandB: Vec3, quatCorrWxyz: Quat4): Vec3 {
  const vRotW = rotateVec(quatCorrWxyz, vecCross(omegaB, rHandB));
  return [vSensorW[0] + vRotW[0], vSensorW[1] + vRotW[1], vSensorW[2] + vRotW[2]];
}

export function computeArmAngleRad(quatCorrWxyz: Quat4): number {
  const uW = rotateVec(quatCorrWxyz, [1, 0, 0]);
  return Math.atan2(uW[2], Math.hypot(uW[0], uW[1]));
}

export function computeReleaseVectorWorld(vTipW: Vec3): Vec3 {
  const n = vecNorm(vTipW);
  if (n < 1e-9) return ZERO_VEC3;
  const inv = 1.0 / n;
  return [vTipW[0] * inv, vTipW[1] * inv, vTipW[2] * inv];
}

export interface KinematicsConfig {
  odrHz: number;
  gravityMS2: number;
  rHandM: Vec3;
  discardOnClipping: boolean;
  maxDroppedSamplesInPitch: number;
  maxRateDeviationPct: number;
  omegaStillRadS: number;
  accStillMS2: number;
  stillMinDurationS: number;
  accTriggerMS2: number;
  gyroTriggerRadS: number;
  minHandSpeedMS: number;
  preBufferS: number;
  postBufferS: number;
  minPitchDurationS: number;
  maxPitchDurationS: number;
}

export function defaultKinematicsConfig(overrides: Partial<KinematicsConfig> = {}): KinematicsConfig {
  return {
    odrHz: 100.0,
    gravityMS2: DEFAULT_GRAVITY_M_S2,
    rHandM: [0.12, 0.0, 0.0],
    discardOnClipping: false, // Practice/Relative mode default for WT9011DCL; switch to true for high-range IMU
    maxDroppedSamplesInPitch: 2,
    maxRateDeviationPct: 10.0,
    omegaStillRadS: 0.15,
    accStillMS2: 0.5,
    stillMinDurationS: 0.3,
    accTriggerMS2: 45.0,
    gyroTriggerRadS: 14.0,
    minHandSpeedMS: 2.8,
    preBufferS: 0.4,
    postBufferS: 0.3,
    minPitchDurationS: 0.15,
    maxPitchDurationS: 1.5,
    ...overrides,
  };
}

export interface PitchResultSi {
  readonly kind: "pitch";
  readonly pitchId: string;
  readonly timestampHostS: number;
  readonly sampleRateHz: number;
  readonly metrics: {
    readonly handSpeedMS: number;
    readonly tipSpeedMS: number;
    readonly peakGyroRadS: number;
    readonly armAngleRad: number;
    readonly releaseVectorWorld: Vec3;
  };
  readonly accClipped: boolean;
  readonly gyroClipped: boolean;
  readonly waveform: {
    readonly tS: number[];
    readonly accNormMS2: number[];
    readonly gyroNormRadS: number[];
  };
}

export interface PitchDiscard {
  readonly kind: "discard";
  readonly reason: DiscardReason;
  readonly timestampHostS: number;
  readonly details: string;
}

export type AnalysisEvent = PitchResultSi | PitchDiscard;

export interface MotionAnalyzer {
  process(sample: ImuSample): AnalysisEvent | null;
  reset(): void;
}

function makePitchId(counter: number): string {
  const now = new Date();
  const pad = (n: number) => String(n).padStart(2, "0");
  const datePart = `${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}`;
  const timePart = `${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
  return `${datePart}-${timePart}-${String(counter).padStart(3, "0")}`;
}

export class ShadowPitchAnalyzer implements MotionAnalyzer {
  private cfg: KinematicsConfig;
  private dt: number;
  private minStillSamples: number;
  private preBufLen: number;
  private postBufLen: number;
  private minPitchSamples: number;
  private maxPitchSamples: number;
  private rateWinLen: number;
  private pitchCounter = 0;

  private state: "IDLE" | "PITCHING" | "POST_BUFFER" = "IDLE";
  private tiltCorrQ: Quat4 = IDENTITY_QUAT;
  private accBiasW: Vec3 = ZERO_VEC3;
  private stillRun: ImuSample[] = [];
  private stillSeqs: Set<number> = new Set();
  private lastStillSeq: number | null = null;
  private preBuf: ImuSample[] = [];
  private rateWindow: Array<[number, number]> = [];
  private pitchSamples: ImuSample[] = [];
  private pitchTiltQ: Quat4 = IDENTITY_QUAT;
  private pitchBiasW: Vec3 = ZERO_VEC3;
  private postCount = 0;

  constructor(config: Partial<KinematicsConfig> = {}) {
    this.cfg = defaultKinematicsConfig(config);
    this.dt = 1.0 / this.cfg.odrHz;
    this.minStillSamples = Math.max(1, Math.round(this.cfg.stillMinDurationS * this.cfg.odrHz));
    this.preBufLen = Math.max(1, Math.round(this.cfg.preBufferS * this.cfg.odrHz));
    this.postBufLen = Math.max(1, Math.round(this.cfg.postBufferS * this.cfg.odrHz));
    this.minPitchSamples = Math.max(2, Math.round(this.cfg.minPitchDurationS * this.cfg.odrHz));
    this.maxPitchSamples = Math.max(this.minPitchSamples + 1, Math.round(this.cfg.maxPitchDurationS * this.cfg.odrHz));
    this.rateWinLen = Math.max(50, Math.round(2.5 * this.cfg.odrHz));
  }

  updateConfig(partial: Partial<KinematicsConfig>): void {
    this.cfg = { ...this.cfg, ...partial };
    this.dt = 1.0 / this.cfg.odrHz;
  }

  reset(): void {
    this.state = "IDLE";
    this.tiltCorrQ = IDENTITY_QUAT;
    this.accBiasW = ZERO_VEC3;
    this.stillRun = [];
    this.stillSeqs.clear();
    this.lastStillSeq = null;
    this.preBuf = [];
    this.rateWindow = [];
    this.pitchSamples = [];
    this.pitchTiltQ = IDENTITY_QUAT;
    this.pitchBiasW = ZERO_VEC3;
    this.postCount = 0;
  }

  private isStill(s: ImuSample): boolean {
    if (!s.quatValid || !s.quatWxyz) return false;
    if ((s.flags & SampleFlags.QUAT_INVALID) !== 0) return false;
    return (
      vecNorm(s.gyroRadS) < this.cfg.omegaStillRadS &&
      Math.abs(vecNorm(s.accMS2) - this.cfg.gravityMS2) < this.cfg.accStillMS2
    );
  }

  private updateStillness(s: ImuSample): void {
    if (!this.isStill(s)) {
      this.stillRun = [];
      return;
    }
    this.stillRun.push(s);
    if (this.stillRun.length > this.minStillSamples) this.stillRun.shift();
    if (this.stillRun.length < this.minStillSamples) return;

    const n = this.stillRun.length;
    let sx = 0, sy = 0, sz = 0;
    for (const item of this.stillRun) {
      const aw = rotateVec(item.quatWxyz!, item.accMS2);
      sx += aw[0];
      sy += aw[1];
      sz += aw[2];
    }
    const qTilt = quatShortestArc([sx / n, sy / n, sz / n], [0, 0, 1]);

    let bx = 0, by = 0, bz = 0;
    for (const item of this.stillRun) {
      const aLin = removeGravity(item.accMS2, item.quatWxyz!, this.cfg.gravityMS2, ZERO_VEC3, qTilt);
      bx += aLin[0];
      by += aLin[1];
      bz += aLin[2];
    }
    this.tiltCorrQ = qTilt;
    this.accBiasW = [bx / n, by / n, bz / n];
    this.lastStillSeq = s.seq;
    this.stillSeqs.add(s.seq);
  }

  private isTriggered(s: ImuSample): boolean {
    return vecNorm(s.accMS2) >= this.cfg.accTriggerMS2 || vecNorm(s.gyroRadS) >= this.cfg.gyroTriggerRadS;
  }

  private isBelowEnd(s: ImuSample): boolean {
    return vecNorm(s.accMS2) < 0.5 * this.cfg.accTriggerMS2 && vecNorm(s.gyroRadS) < 0.5 * this.cfg.gyroTriggerRadS;
  }

  private rollingEffectiveHz(): number | null {
    if (this.rateWindow.length < 20) return null;
    const [t0, seq0] = this.rateWindow[0];
    const [t1, seq1] = this.rateWindow[this.rateWindow.length - 1];
    const dt = t1 - t0;
    return dt >= 0.5 ? (seq1 - seq0) / dt : null;
  }

  private selectT0Slice(): ImuSample[] {
    if (this.preBuf.length === 0) return [];
    for (let i = this.preBuf.length - 1; i >= 0; i--) {
      if (this.preBuf[i].seq === this.lastStillSeq || this.stillSeqs.has(this.preBuf[i].seq)) {
        return this.preBuf.slice(i);
      }
    }
    for (let i = this.preBuf.length - 1; i >= 0; i--) {
      if (this.isStill(this.preBuf[i])) {
        return this.preBuf.slice(i);
      }
    }
    return this.preBuf.slice();
  }

  private finalizePitch(): AnalysisEvent | null {
    const samples = this.pitchSamples;
    const tiltQ = this.pitchTiltQ;
    const biasW = this.pitchBiasW;

    this.state = "IDLE";
    this.pitchSamples = [];
    this.postCount = 0;
    this.stillRun = [];
    this.preBuf = [];

    if (samples.length < this.minPitchSamples) return null;

    // Composite gate: require both acceleration and gyro energy to suppress wrist-flick false triggers
    let peakAccCand = 0;
    let peakGyroCand = 0;
    for (const s of samples) {
      const an = vecNorm(s.accMS2);
      const gn = vecNorm(s.gyroRadS);
      if (an > peakAccCand) peakAccCand = an;
      if (gn > peakGyroCand) peakGyroCand = gn;
    }
    if (peakAccCand < 0.8 * this.cfg.accTriggerMS2 || peakGyroCand < 0.8 * this.cfg.gyroTriggerRadS) {
      return null;
    }

    const lastTs = samples[samples.length - 1].tHostS;

    for (const s of samples) {
      if (!s.quatValid || !s.quatWxyz || (s.flags & SampleFlags.QUAT_INVALID) !== 0) {
        return { kind: "discard", reason: "quat_invalid", timestampHostS: lastTs, details: `seq=${s.seq}` };
      }
    }

    let totalGaps = 0;
    for (let i = 1; i < samples.length; i++) totalGaps += samples[i].gapSamples;
    if (totalGaps > this.cfg.maxDroppedSamplesInPitch) {
      return {
        kind: "discard",
        reason: "packet_gap",
        timestampHostS: lastTs,
        details: `gap_samples=${totalGaps} > ${this.cfg.maxDroppedSamplesInPitch}`,
      };
    }

    const effHz = this.rollingEffectiveHz();
    if (effHz !== null) {
      const devPct = (Math.abs(effHz - this.cfg.odrHz) / this.cfg.odrHz) * 100.0;
      if (devPct > this.cfg.maxRateDeviationPct) {
        return {
          kind: "discard",
          reason: "rate_mismatch",
          timestampHostS: lastTs,
          details: `effective_hz=${effHz.toFixed(2)}, configured=${this.cfg.odrHz.toFixed(2)}`,
        };
      }
    }

    const accClipped = samples.some((s) => (s.flags & SampleFlags.ACC_CLIPPED) !== 0);
    const gyroClipped = samples.some((s) => (s.flags & SampleFlags.GYRO_CLIPPED) !== 0);
    if (this.cfg.discardOnClipping && (accClipped || gyroClipped)) {
      return { kind: "discard", reason: "saturated", timestampHostS: lastTs, details: "sensor clipping detected" };
    }

    const accLinList: Vec3[] = [];
    const tS: number[] = [];
    const accNormMS2: number[] = [];
    const gyroNormRadS: number[] = [];
    let peakGyro = -1;
    let idxR = 0;

    for (let i = 0; i < samples.length; i++) {
      const s = samples[i];
      accLinList.push(removeGravity(s.accMS2, s.quatWxyz!, this.cfg.gravityMS2, biasW, tiltQ));
      tS.push(Number((i * this.dt).toFixed(6)));
      accNormMS2.push(vecNorm(s.accMS2));
      const gn = vecNorm(s.gyroRadS);
      gyroNormRadS.push(gn);
      if (gn > peakGyro) {
        peakGyro = gn;
        idxR = i;
      }
    }

    const velocities = trapezoidIntegrate(accLinList, this.dt, ZERO_VEC3);
    const sR = samples[idxR];
    const qCorrR = quatNormalize(quatMul(tiltQ, sR.quatWxyz!)) ?? IDENTITY_QUAT;
    const vHandW = velocities[idxR];
    const handSpeedMS = vecNorm(vHandW);
    if (handSpeedMS < this.cfg.minHandSpeedMS) {
      return null;
    }
    const vTipW = computeTipVelocityWorld(vHandW, sR.gyroRadS, this.cfg.rHandM, qCorrR);

    this.pitchCounter += 1;
    return {
      kind: "pitch",
      pitchId: makePitchId(this.pitchCounter),
      timestampHostS: lastTs,
      sampleRateHz: this.cfg.odrHz,
      metrics: {
        handSpeedMS,
        tipSpeedMS: vecNorm(vTipW),
        peakGyroRadS: peakGyro,
        armAngleRad: computeArmAngleRad(qCorrR),
        releaseVectorWorld: computeReleaseVectorWorld(vTipW),
      },
      accClipped,
      gyroClipped,
      waveform: { tS, accNormMS2, gyroNormRadS },
    };
  }

  process(sample: ImuSample): AnalysisEvent | null {
    this.rateWindow.push([sample.tHostS, sample.seq]);
    if (this.rateWindow.length > this.rateWinLen) this.rateWindow.shift();

    if (this.state === "IDLE") {
      this.updateStillness(sample);
      if (this.isTriggered(sample)) {
        this.pitchSamples = this.selectT0Slice();
        this.pitchSamples.push(sample);
        this.pitchTiltQ = this.tiltCorrQ;
        this.pitchBiasW = this.accBiasW;
        this.state = "PITCHING";
        this.postCount = 0;
        return null;
      }
      this.preBuf.push(sample);
      if (this.preBuf.length > this.preBufLen) this.preBuf.shift();
      if (this.stillSeqs.size > this.preBufLen * 4 && this.preBuf.length > 0) {
        const minSeq = this.preBuf[0].seq;
        for (const q of this.stillSeqs) {
          if (q < minSeq) this.stillSeqs.delete(q);
        }
      }
      return null;
    }

    // Active throw: NEVER run stillness/ZUPT here
    this.pitchSamples.push(sample);
    if (this.pitchSamples.length >= this.maxPitchSamples) {
      return this.finalizePitch();
    }

    if (this.state === "PITCHING") {
      if (this.isBelowEnd(sample)) {
        this.state = "POST_BUFFER";
        this.postCount = 1;
      }
      return null;
    }

    if (this.isTriggered(sample)) {
      this.state = "PITCHING";
      this.postCount = 0;
      return null;
    }
    this.postCount += 1;
    if (this.postCount >= this.postBufLen) {
      return this.finalizePitch();
    }
    return null;
  }
}

export function computeStdDev(values: number[]): number | null {
  if (values.length < 2) return null;
  const mean = values.reduce((a, b) => a + b, 0) / values.length;
  const variance = values.reduce((acc, v) => acc + (v - mean) * (v - mean), 0) / (values.length - 1);
  return Math.sqrt(variance);
}
