/**
 * Persistent user settings stored in localStorage.
 */

import type { Mat3, Vec3 } from "./sensors/base.ts";
import { IDENTITY_MAT3, ROT_180_Y, ROT_180_Z } from "./sensors/wt9011dcl.ts";

export type MountingPreset = "identity" | "rot180z" | "rot180y";

export interface AppSettings {
  discardOnClipping: boolean;
  accOffsetMS2: [number, number, number];
  offsetCalibrated: boolean;
  mountingPreset: MountingPreset;
  rHandM: [number, number, number];
  accTriggerMS2: number;
  gyroTriggerRadS: number;
  wsUrl: string;
}

const STORAGE_KEY = "kml.settings.v1";

export function defaultSettings(): AppSettings {
  const params = new URLSearchParams(window.location.search);
  return {
    discardOnClipping: false,
    accOffsetMS2: [0, 0, 0],
    offsetCalibrated: false,
    mountingPreset: "identity",
    rHandM: [0.12, 0.0, 0.0],
    accTriggerMS2: 45.0,
    gyroTriggerRadS: 14.0,
    wsUrl: params.get("ws") || "ws://127.0.0.1:8765",
  };
}

export function presetToRotation(preset: MountingPreset): Mat3 {
  if (preset === "rot180z") return ROT_180_Z;
  if (preset === "rot180y") return ROT_180_Y;
  return IDENTITY_MAT3;
}

function isVec3(v: unknown): v is Vec3 {
  return Array.isArray(v) && v.length === 3 && v.every((n) => typeof n === "number" && Number.isFinite(n));
}

export function loadSettings(): AppSettings {
  const base = defaultSettings();
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) return base;
    const parsed = JSON.parse(raw) as Partial<AppSettings>;
    const accOffset: [number, number, number] = isVec3(parsed.accOffsetMS2)
      ? [parsed.accOffsetMS2[0], parsed.accOffsetMS2[1], parsed.accOffsetMS2[2]]
      : base.accOffsetMS2;
    const isNonZeroOffset = accOffset[0] !== 0 || accOffset[1] !== 0 || accOffset[2] !== 0;
    return {
      discardOnClipping: typeof parsed.discardOnClipping === "boolean" ? parsed.discardOnClipping : base.discardOnClipping,
      accOffsetMS2: accOffset,
      offsetCalibrated:
        typeof parsed.offsetCalibrated === "boolean" ? parsed.offsetCalibrated : isNonZeroOffset,
      mountingPreset:
        parsed.mountingPreset === "rot180z" || parsed.mountingPreset === "rot180y" || parsed.mountingPreset === "identity"
          ? parsed.mountingPreset
          : base.mountingPreset,
      rHandM: isVec3(parsed.rHandM) ? [parsed.rHandM[0], parsed.rHandM[1], parsed.rHandM[2]] : base.rHandM,
      accTriggerMS2: typeof parsed.accTriggerMS2 === "number" && parsed.accTriggerMS2 > 0 ? parsed.accTriggerMS2 : base.accTriggerMS2,
      gyroTriggerRadS: typeof parsed.gyroTriggerRadS === "number" && parsed.gyroTriggerRadS > 0 ? parsed.gyroTriggerRadS : base.gyroTriggerRadS,
      wsUrl: typeof parsed.wsUrl === "string" && parsed.wsUrl.trim() ? parsed.wsUrl.trim() : base.wsUrl,
    };
  } catch {
    return base;
  }
}

export function saveSettings(settings: AppSettings): void {
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(settings));
  } catch {
    // Ignore quota or private mode failures
  }
}
