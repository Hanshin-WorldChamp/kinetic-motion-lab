/**
 * Offline JSONL replay SensorSource for testing & calibration inside the browser.
 */

import type { ImuSample, SensorCapabilities, SensorSource, SensorStats } from "./base.ts";
import { ACC_RANGE_G, GYRO_RANGE_DPS, Wt9011FrameDecoder } from "./wt9011dcl.ts";
import type { Wt9011dclConfig } from "./wt9011dcl.ts";

export function hexToBytes(hex: string): Uint8Array {
  const clean = hex.trim();
  const len = clean.length >> 1;
  const out = new Uint8Array(len);
  for (let i = 0; i < len; i++) {
    out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
  }
  return out;
}

export class JsonlReplaySensor implements SensorSource {
  private readonly text: string;
  private readonly label: string;
  private readonly cfg: Wt9011dclConfig;
  private readonly speed: number;
  private decoder: Wt9011FrameDecoder;
  private connected = false;

  constructor(jsonlText: string, label: string, config: Wt9011dclConfig, speed = 1.0) {
    this.text = jsonlText;
    this.label = label;
    this.cfg = config;
    this.speed = speed;
    this.decoder = new Wt9011FrameDecoder(config);
  }

  capabilities(): SensorCapabilities {
    return {
      maxAccG: ACC_RANGE_G,
      maxGyroDps: GYRO_RANGE_DPS,
      supportedOdrHz: [this.cfg.odrHz],
      hasQuaternion: this.cfg.ahrsEnabled,
      hasMagnetometer: false,
      hasHardwareTimestamp: false,
    };
  }

  stats(): SensorStats {
    return {
      connected: this.connected,
      sensorId: `REPLAY: ${this.label}`,
      configuredHz: this.cfg.odrHz,
      effectiveHz: this.decoder.effectiveHz(),
      droppedPackets: this.decoder.droppedPackets,
    };
  }

  async connect(): Promise<void> {
    this.decoder = new Wt9011FrameDecoder(this.cfg);
    this.connected = true;
  }

  async disconnect(): Promise<void> {
    this.connected = false;
  }

  async *stream(): AsyncIterable<ImuSample> {
    const lines = this.text.split(/\r?\n/);
    let prevT: number | null = null;
    for (const line of lines) {
      if (!this.connected) return;
      const trimmed = line.trim();
      if (!trimmed) continue;
      const rec = JSON.parse(trimmed) as { t_host_s: number; hex: string };
      const tHostS = Number(rec.t_host_s);
      if (this.speed > 0 && prevT !== null) {
        const dtMs = ((tHostS - prevT) * 1000) / this.speed;
        if (dtMs > 0) {
          await new Promise((resolve) => setTimeout(resolve, dtMs));
        }
      }
      prevT = tHostS;
      const samples = this.decoder.feedNotification(tHostS, hexToBytes(rec.hex));
      for (const sample of samples) {
        yield sample;
      }
    }
    this.connected = false;
  }
}
