import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

import {
  DEFAULT_GRAVITY_M_S2 as G,
  ShadowPitchAnalyzer,
  computeArmAngleRad,
  computeTipVelocityWorld,
  quatShortestArc,
  removeGravity,
  vecNorm,
} from "../src/kinematics.ts";
import { SampleFlags } from "../src/sensors/base.ts";
import type { ImuSample, Quat4, Vec3 } from "../src/sensors/base.ts";
import { hexToBytes } from "../src/sensors/replay.ts";
import { Wt9011FrameDecoder, defaultWt9011Config } from "../src/sensors/wt9011dcl.ts";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, "../..");

function makeSample(
  seq: number,
  tHostS: number,
  accMS2: Vec3 = [0, 0, G],
  gyroRadS: Vec3 = [0, 0, 0],
  quatWxyz: Quat4 | null = [1, 0, 0, 0],
  quatValid = true,
  gapSamples = 0,
  flags: number = SampleFlags.NONE,
): ImuSample {
  return {
    seq,
    tHostS,
    tSensorS: null,
    accMS2,
    gyroRadS,
    quatWxyz,
    quatSource: quatValid ? "ahrs" : "none",
    quatValid,
    magUT: null,
    gapSamples,
    flags,
  };
}

test("stationary 6 faces gravity removal", () => {
  const faces: Vec3[] = [
    [G, 0, 0],
    [-G, 0, 0],
    [0, G, 0],
    [0, -G, 0],
    [0, 0, G],
    [0, 0, -G],
  ];
  for (const accB of faces) {
    const q = quatShortestArc(accB, [0, 0, 1]);
    const aLin = removeGravity(accB, q, G);
    assert.ok(vecNorm(aLin) < 1e-6, `Expected near zero for ${accB}, got ${aLin}`);
  }
});

test("known omega cross r and arm angle atan2", () => {
  const half = Math.PI / 4;
  const q90z: Quat4 = [Math.cos(half), 0, 0, Math.sin(half)];
  const vTip = computeTipVelocityWorld([10, 2, -1], [0, 0, 10], [0.12, 0, 0], q90z);
  assert.ok(Math.abs(vTip[0] - 8.8) < 1e-6);
  assert.ok(Math.abs(vTip[1] - 2.0) < 1e-6);
  assert.ok(Math.abs(vTip[2] - -1.0) < 1e-6);

  const qUp45: Quat4 = [Math.cos(-Math.PI / 8), 0, Math.sin(-Math.PI / 8), 0];
  assert.ok(Math.abs((computeArmAngleRad(qUp45) * 180) / Math.PI - 45) < 1e-6);
  const qUp90: Quat4 = [Math.cos(-Math.PI / 4), 0, Math.sin(-Math.PI / 4), 0];
  assert.ok(Math.abs((computeArmAngleRad(qUp90) * 180) / Math.PI - 90) < 1e-6);
});

test("rejects wrist-flick small motion and resets AHRS on reconnect", () => {
  const az = new ShadowPitchAnalyzer({ odrHz: 100 });
  let seq = 0;
  let t = 0;
  for (let i = 0; i < 40; i++) az.process(makeSample(seq++, (t += 0.01)));
  const evs = [];
  for (let i = 0; i < 20; i++) {
    const ev = az.process(makeSample(seq++, (t += 0.01), [5, 0, G], [0, 19, 0]));
    if (ev) evs.push(ev);
  }
  for (let i = 0; i < 40; i++) {
    const ev = az.process(makeSample(seq++, (t += 0.01)));
    if (ev) evs.push(ev);
  }
  assert.equal(evs.length, 0);

  // AHRS must re-initialize immediately after resetTransportState()
  const make61 = (azRaw: number) => {
    const buf = new Uint8Array(20);
    buf[0] = 0x55;
    buf[1] = 0x61;
    const view = new DataView(buf.buffer);
    view.setInt16(6, azRaw, true);
    return buf;
  };
  const dec = new Wt9011FrameDecoder(defaultWt9011Config());
  const s1 = dec.feedNotification(1.0, make61(2048))[0];
  assert.ok(s1.quatWxyz && s1.quatWxyz[0] > 0.99);
  dec.resetTransportState();
  const s2 = dec.feedNotification(2.0, make61(-2048))[0];
  assert.ok(s2.quatWxyz && Math.abs(s2.quatWxyz[0]) < 0.05);
});

test("no mid-throw ZUPT and discard reasons", () => {
  const az = new ShadowPitchAnalyzer({ odrHz: 100, accTriggerMS2: 25, gyroTriggerRadS: 8, postBufferS: 0.5, discardOnClipping: true });
  let seq = 0;
  let t = 0;
  for (let i = 0; i < 40; i++) az.process(makeSample(seq++, (t += 0.01)));
  for (let i = 0; i < 20; i++) az.process(makeSample(seq++, (t += 0.01), [20, 0, G], [0, 15, 0]));
  for (let i = 0; i < 35; i++) az.process(makeSample(seq++, (t += 0.01)));
  for (let i = 0; i < 10; i++) az.process(makeSample(seq++, (t += 0.01), [20, 0, G], [0, i === 9 ? 20 : 10, 0]));
  const events = [];
  for (let i = 0; i < 60; i++) {
    const ev = az.process(makeSample(seq++, (t += 0.01)));
    if (ev) events.push(ev);
  }
  assert.equal(events.length, 1);
  assert.equal(events[0].kind, "pitch");
  if (events[0].kind === "pitch") {
    assert.ok(Math.abs(events[0].metrics.handSpeedMS - 5.9) < 1e-6, `got ${events[0].metrics.handSpeedMS}`);
  }

  // Saturated discard
  const azSat = new ShadowPitchAnalyzer({ odrHz: 100, discardOnClipping: true });
  seq = 0;
  t = 0;
  for (let i = 0; i < 40; i++) azSat.process(makeSample(seq++, (t += 0.01)));
  for (let i = 0; i < 25; i++) {
    azSat.process(makeSample(seq++, (t += 0.01), [50, 0, G], [0, 16, 0], [1, 0, 0, 0], true, 0, i === 5 ? SampleFlags.GYRO_CLIPPED : 0));
  }
  const satEvents = [];
  for (let i = 0; i < 35; i++) {
    const ev = azSat.process(makeSample(seq++, (t += 0.01)));
    if (ev) satEvents.push(ev);
  }
  assert.equal(satEvents.length, 1);
  assert.equal(satEvents[0].kind, "discard");
  if (satEvents[0].kind === "discard") assert.equal(satEvents[0].reason, "saturated");
});

test("real logs cross-validation against Python implementation", (t) => {
  const s60Path = path.join(REPO_ROOT, "data/raw/stationary_60s.jsonl");
  const swPath = path.join(REPO_ROOT, "data/raw/sat_wrist.jsonl");
  if (!fs.existsSync(s60Path) || !fs.existsSync(swPath)) {
    t.skip("data/raw/*.jsonl not present (CI environment)");
    return;
  }

  const decodeFile = (p: string) => {
    const dec = new Wt9011FrameDecoder(defaultWt9011Config({ accOffsetMS2: [6.994, 6.437, 9.507] }));
    const out: ImuSample[] = [];
    for (const line of fs.readFileSync(p, "utf-8").split(/\r?\n/)) {
      if (!line.trim()) continue;
      const rec = JSON.parse(line) as { t_host_s: number; hex: string };
      out.push(...dec.feedNotification(rec.t_host_s, hexToBytes(rec.hex)));
    }
    return out;
  };

  // stationary_60s: 0 gaps, 0 false triggers
  const s60 = decodeFile(s60Path);
  assert.equal(s60.length, 5960);
  assert.equal(s60.reduce((a, s) => a + s.gapSamples, 0), 0);
  const az60 = new ShadowPitchAnalyzer({ odrHz: 100 });
  const ev60 = s60.map((s) => az60.process(s)).filter((e) => e !== null);
  assert.equal(ev60.length, 0);

  // sat_wrist: matches Python (40.7 / 57.0 / +46.0 and 49.9 / 62.2 / +49.2) with both clip flags set
  const sw = decodeFile(swPath);
  const azSw = new ShadowPitchAnalyzer({ odrHz: 100, discardOnClipping: false, accTriggerMS2: 45, gyroTriggerRadS: 14 });
  const evSw = sw.map((s) => azSw.process(s)).filter((e): e is Extract<typeof e, { kind: "pitch" }> => e !== null && e.kind === "pitch");
  assert.equal(evSw.length, 2);
  assert.ok(evSw[0].accClipped && evSw[0].gyroClipped);
  assert.ok(Math.abs(evSw[0].metrics.handSpeedMS * 3.6 - 40.7) < 0.2, `got ${evSw[0].metrics.handSpeedMS * 3.6}`);
  assert.ok(Math.abs(evSw[0].metrics.tipSpeedMS * 3.6 - 57.0) < 0.2, `got ${evSw[0].metrics.tipSpeedMS * 3.6}`);
  assert.ok(Math.abs((evSw[0].metrics.armAngleRad * 180) / Math.PI - 46.0) < 0.2);

  assert.ok(Math.abs(evSw[1].metrics.handSpeedMS * 3.6 - 49.9) < 0.2);
  assert.ok(Math.abs(evSw[1].metrics.tipSpeedMS * 3.6 - 62.2) < 0.2);
  assert.ok(Math.abs((evSw[1].metrics.armAngleRad * 180) / Math.PI - 49.2) < 0.2);
});
