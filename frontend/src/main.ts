import {
  DEFAULT_GRAVITY_M_S2,
  ShadowPitchAnalyzer,
  computeStdDev,
} from "./kinematics.ts";
import type { PitchResultSi } from "./kinematics.ts";
import { SensorDisconnected } from "./sensors/base.ts";
import type { SensorSource, Vec3 } from "./sensors/base.ts";
import { WebBluetoothTransport, isWebBluetoothSupported } from "./sensors/bleTransport.ts";
import { JsonlReplaySensor } from "./sensors/replay.ts";
import { G_M_S2, Wt9011WebBleSensor, defaultWt9011Config } from "./sensors/wt9011dcl.ts";
import { WebSocketBridge } from "./sensors/wsBridge.ts";
import type { PitchResultMessage, StatusMessage } from "./sensors/wsBridge.ts";
import { loadSettings, presetToRotation, saveSettings } from "./storage.ts";
import type { AppSettings, MountingPreset } from "./storage.ts";
import { renderWaveformCanvas } from "./waveform.ts";
import type { WaveformSeries } from "./waveform.ts";

type SourceMode = "ble" | "ws" | "replay";

interface PitchEntry {
  seqNum: number;
  pitchId: string;
  tipKmh: number;
  handKmh: number;
  peakGyroDps: number;
  armAngleDeg: number;
  accClipped: boolean;
  gyroClipped: boolean;
  waveform: WaveformSeries;
}

const MAX_HISTORY = 10;
const RAD_TO_DEG = 180.0 / Math.PI;
const DISCARD_LABELS: Record<string, string> = {
  packet_gap: "PACKET GAP",
  rate_mismatch: "RATE MISMATCH",
  saturated: "SATURATED",
  quat_invalid: "QUAT INVALID",
};

function mustEl<T extends HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw new Error(`Missing required element #${id}`);
  return node as T;
}

const el = {
  modeBle: mustEl<HTMLButtonElement>("mode-ble-btn"),
  modeWs: mustEl<HTMLButtonElement>("mode-ws-btn"),
  modeReplay: mustEl<HTMLButtonElement>("mode-replay-btn"),
  connectBtn: mustEl<HTMLButtonElement>("connect-btn"),
  replayFileInput: mustEl<HTMLInputElement>("replay-file-input"),
  settingsBtn: mustEl<HTMLButtonElement>("settings-btn"),

  connDot: mustEl<HTMLElement>("conn-dot"),
  connText: mustEl<HTMLElement>("conn-text"),
  sensorDot: mustEl<HTMLElement>("sensor-dot"),
  sensorId: mustEl<HTMLElement>("sensor-id"),
  effectiveHz: mustEl<HTMLElement>("effective-hz"),
  droppedPackets: mustEl<HTMLElement>("dropped-packets"),
  discardBadge: mustEl<HTMLElement>("discard-badge"),
  discardReason: mustEl<HTMLElement>("discard-reason"),
  infoBanner: mustEl<HTMLElement>("info-banner"),

  heroCard: mustEl<HTMLElement>("hero-card"),
  clipTag: mustEl<HTMLElement>("clip-tag"),
  latestPitchId: mustEl<HTMLElement>("latest-pitch-id"),
  metricTip: mustEl<HTMLElement>("metric-tip"),
  metricBestTip: mustEl<HTMLElement>("metric-best-tip"),
  metricBestDelta: mustEl<HTMLElement>("metric-best-delta"),
  metricTipSd: mustEl<HTMLElement>("metric-tip-sd"),
  metricHand: mustEl<HTMLElement>("metric-hand"),
  metricGyro: mustEl<HTMLElement>("metric-gyro"),
  metricArm: mustEl<HTMLElement>("metric-arm"),
  metricArmSd: mustEl<HTMLElement>("metric-arm-sd"),
  armIndicator: mustEl<HTMLElement>("arm-angle-indicator"),

  overlayModeBtn: mustEl<HTMLButtonElement>("overlay-mode-btn"),
  overlayLegend: mustEl<HTMLElement>("overlay-legend"),
  canvasWrap: mustEl<HTMLElement>("canvas-wrap"),
  canvas: mustEl<HTMLCanvasElement>("waveform-canvas"),
  waveformEmpty: mustEl<HTMLElement>("waveform-empty"),

  exportCsvBtn: mustEl<HTMLButtonElement>("export-csv-btn"),
  clearHistoryBtn: mustEl<HTMLButtonElement>("clear-history-btn"),
  historyTbody: mustEl<HTMLElement>("history-tbody"),

  settingsModal: mustEl<HTMLElement>("settings-modal"),
  settingsCloseBtn: mustEl<HTMLButtonElement>("settings-close-btn"),
  settingsSaveBtn: mustEl<HTMLButtonElement>("settings-save-btn"),
  setModeSelect: mustEl<HTMLSelectElement>("set-clip-mode"),
  setMounting: mustEl<HTMLSelectElement>("set-mounting"),
  setOffX: mustEl<HTMLInputElement>("set-off-x"),
  setOffY: mustEl<HTMLInputElement>("set-off-y"),
  setOffZ: mustEl<HTMLInputElement>("set-off-z"),
  calibBtn: mustEl<HTMLButtonElement>("calib-flat-btn"),
  calibStatus: mustEl<HTMLElement>("calib-status"),
  setRx: mustEl<HTMLInputElement>("set-r-x"),
  setRy: mustEl<HTMLInputElement>("set-r-y"),
  setRz: mustEl<HTMLInputElement>("set-r-z"),
  setAccTrig: mustEl<HTMLInputElement>("set-acc-trig"),
  setGyroTrig: mustEl<HTMLInputElement>("set-gyro-trig"),
  setWsUrl: mustEl<HTMLInputElement>("set-ws-url"),
};

let settings: AppSettings = loadSettings();
let mode: SourceMode = isWebBluetoothSupported() ? "ble" : "ws";
let activeBleSensor: Wt9011WebBleSensor | null = null;
let activeSensor: SensorSource | null = null;
let wsBridge: WebSocketBridge | null = null;
let statusTimer: number | null = null;
let analyzer = buildAnalyzer();

let history: PitchEntry[] = [];
let allPitches: PitchEntry[] = [];
let bestPitch: PitchEntry | null = null;
let totalCount = 0;
let overlayMode: "prev" | "best" = "prev";
let selectedOverlayId: string | null = null;
let lastDiscardReason: string | null = null;

function buildAnalyzer(): ShadowPitchAnalyzer {
  return new ShadowPitchAnalyzer({
    odrHz: 100.0,
    gravityMS2: DEFAULT_GRAVITY_M_S2,
    rHandM: settings.rHandM,
    discardOnClipping: settings.discardOnClipping,
    accTriggerMS2: settings.accTriggerMS2,
    gyroTriggerRadS: settings.gyroTriggerRadS,
  });
}

function buildWtConfig() {
  return defaultWt9011Config({
    accOffsetMS2: settings.accOffsetMS2,
    pcbToBodyRotation: presetToRotation(settings.mountingPreset),
  });
}

function setBanner(text: string | null): void {
  if (!text) {
    el.infoBanner.hidden = true;
    el.infoBanner.textContent = "";
    return;
  }
  el.infoBanner.hidden = false;
  el.infoBanner.textContent = text;
}

function setConnUi(connected: boolean, label: string, isWarn = false): void {
  el.connDot.classList.remove("dot-on", "dot-warn", "dot-off");
  el.connDot.classList.add(connected ? "dot-on" : isWarn ? "dot-warn" : "dot-off");
  el.connText.textContent = label;
}

function setSensorUi(connected: boolean, id: string, effHz: number, cfgHz: number, drops: number): void {
  el.sensorDot.classList.remove("dot-on", "dot-warn", "dot-off");
  el.sensorDot.classList.add(connected ? "dot-on" : "dot-warn");
  el.sensorId.textContent = id;
  el.effectiveHz.textContent = `${effHz.toFixed(1)} / ${cfgHz.toFixed(0)} Hz`;
  el.droppedPackets.textContent = String(drops);
}

function updateDiscardBadge(reason: string | null): void {
  lastDiscardReason = reason;
  if (!reason) {
    el.discardBadge.hidden = true;
    el.discardBadge.classList.remove("discard-critical");
    return;
  }
  el.discardBadge.hidden = false;
  el.discardReason.textContent = DISCARD_LABELS[reason] || reason.toUpperCase();
  el.discardBadge.classList.toggle("discard-critical", reason === "saturated" || reason === "quat_invalid");
}

function updateConnectButton(): void {
  const isConnected = activeSensor !== null || wsBridge !== null;
  el.connectBtn.classList.toggle("is-connected", isConnected);
  if (mode === "ble") {
    el.connectBtn.textContent = activeSensor ? "DISCONNECT BLE" : "CONNECT BLE";
  } else if (mode === "ws") {
    el.connectBtn.textContent = wsBridge ? "DISCONNECT WS" : "CONNECT WS";
  } else {
    el.connectBtn.textContent = "LOAD JSONL";
  }
}

function syncModeButtons(): void {
  el.modeBle.classList.toggle("is-active", mode === "ble");
  el.modeWs.classList.toggle("is-active", mode === "ws");
  el.modeReplay.classList.toggle("is-active", mode === "replay");
}

function setMode(next: SourceMode): void {
  if (mode === next) return;
  void disconnectAll();
  mode = next;
  syncModeButtons();
  updateConnectButton();
  refreshPlatformBanner();
}

function needsInitialCalibration(): boolean {
  const [bx, by, bz] = settings.accOffsetMS2;
  return !settings.offsetCalibrated && bx === 0 && by === 0 && bz === 0;
}

function refreshPlatformBanner(): void {
  if (mode === "ble" && !isWebBluetoothSupported()) {
    setBanner(
      "このブラウザは Web Bluetooth 非対応です。macOS / Android は Chrome・Edge、iPad / iPhone は無料アプリ「Bluefy」で開くか、LOCAL WS / JSONL モードをご利用ください。",
    );
  } else if (mode === "ble" && activeBleSensor && needsInitialCalibration()) {
    setBanner(
      "初回接続: センサーを水平（+Z 上向き）に置いて ⚙ 設定 → 「1-TAP FLAT CALIBRATE (1s)」を実行すると重力オフセットが校正されます。",
    );
  } else {
    setBanner(null);
  }
}

function convertSiResult(res: PitchResultSi): PitchEntry {
  totalCount += 1;
  return {
    seqNum: totalCount,
    pitchId: res.pitchId,
    tipKmh: res.metrics.tipSpeedMS * 3.6,
    handKmh: res.metrics.handSpeedMS * 3.6,
    peakGyroDps: res.metrics.peakGyroRadS * RAD_TO_DEG,
    armAngleDeg: res.metrics.armAngleRad * RAD_TO_DEG,
    accClipped: res.accClipped,
    gyroClipped: res.gyroClipped,
    waveform: {
      t_s: res.waveform.tS,
      acc_norm_g: res.waveform.accNormMS2.map((a) => a / DEFAULT_GRAVITY_M_S2),
      gyro_norm_dps: res.waveform.gyroNormRadS.map((g) => g * RAD_TO_DEG),
    },
  };
}

function recordPitch(entry: PitchEntry): void {
  if (!bestPitch || entry.tipKmh > bestPitch.tipKmh) {
    bestPitch = entry;
  }
  allPitches.push(entry);
  history.unshift(entry);
  if (history.length > MAX_HISTORY) history.pop();

  updateDiscardBadge(null);
  renderMetrics(entry);
  renderHistory();
  drawWaveform();
}

function renderMetrics(entry: PitchEntry): void {
  el.latestPitchId.textContent = entry.pitchId;
  el.metricTip.textContent = entry.tipKmh.toFixed(1);
  el.metricHand.textContent = entry.handKmh.toFixed(1);
  el.metricGyro.textContent = String(Math.round(entry.peakGyroDps));
  el.metricArm.textContent = entry.armAngleDeg.toFixed(1);

  const clamped = Math.max(-90, Math.min(90, entry.armAngleDeg));
  el.armIndicator.style.left = `${((clamped + 90) / 180) * 100}%`;

  const clipped = entry.accClipped || entry.gyroClipped;
  el.clipTag.hidden = !clipped;
  if (clipped) {
    const parts: string[] = [];
    if (entry.accClipped) parts.push("ACC");
    if (entry.gyroClipped) parts.push("GYRO");
    el.clipTag.textContent = `CLIPPED: ${parts.join("+")} (REF)`;
  }

  const bestVal = bestPitch ? bestPitch.tipKmh : entry.tipKmh;
  el.metricBestTip.textContent = bestVal.toFixed(1);
  if (bestPitch && bestPitch.pitchId === entry.pitchId) {
    el.metricBestDelta.textContent = totalCount === 1 ? "FIRST" : "NEW BEST";
    el.metricBestDelta.classList.add("is-best");
  } else {
    const delta = entry.tipKmh - bestVal;
    el.metricBestDelta.textContent = `Δ ${delta >= 0 ? "+" : ""}${delta.toFixed(1)}`;
    el.metricBestDelta.classList.remove("is-best");
  }

  const armSd = computeStdDev(history.map((h) => h.armAngleDeg));
  el.metricArmSd.textContent = armSd !== null ? `SD ±${armSd.toFixed(1)}°` : "SD --";
  const tipSd = computeStdDev(history.map((h) => h.tipKmh));
  el.metricTipSd.textContent = tipSd !== null ? `SD ±${tipSd.toFixed(1)}` : "SD --";

  el.heroCard.classList.remove("pulse-update");
  void el.heroCard.offsetWidth;
  el.heroCard.classList.add("pulse-update");
}

function resolveOverlay(): { entry: PitchEntry | null; label: string } {
  if (history.length === 0) return { entry: null, label: "" };
  const latest = history[0];
  if (selectedOverlayId && selectedOverlayId !== latest.pitchId) {
    const found = history.find((e) => e.pitchId === selectedOverlayId);
    if (found) return { entry: found, label: `dashed = #${found.seqNum}` };
  }
  if (overlayMode === "best") {
    if (bestPitch && bestPitch.pitchId !== latest.pitchId) {
      return { entry: bestPitch, label: `dashed = BEST #${bestPitch.seqNum}` };
    }
    return { entry: null, label: "" };
  }
  if (history.length >= 2) {
    return { entry: history[1], label: `dashed = PREV #${history[1].seqNum}` };
  }
  return { entry: null, label: "" };
}

function drawWaveform(): void {
  const ov = resolveOverlay();
  renderWaveformCanvas(el.canvas, el.canvasWrap, el.waveformEmpty, el.overlayLegend, {
    latest: history[0]?.waveform ?? null,
    overlay: ov.entry?.waveform ?? null,
    overlayLabel: ov.label,
  });
}

function renderHistory(): void {
  const tbody = el.historyTbody;
  tbody.textContent = "";
  if (history.length === 0) {
    const tr = document.createElement("tr");
    tr.className = "empty-row";
    const td = document.createElement("td");
    td.colSpan = 5;
    td.textContent = "No pitches recorded yet";
    tr.appendChild(td);
    tbody.appendChild(tr);
    return;
  }

  const latestId = history[0].pitchId;
  const bestId = bestPitch?.pitchId ?? null;

  for (const entry of history) {
    const tr = document.createElement("tr");
    if (entry.pitchId === latestId) tr.classList.add("is-latest");
    if (entry.pitchId === bestId) tr.classList.add("is-best");
    if (entry.pitchId === selectedOverlayId) tr.classList.add("is-selected");
    tr.addEventListener("click", () => {
      selectedOverlayId = selectedOverlayId === entry.pitchId ? null : entry.pitchId;
      renderHistory();
      drawWaveform();
    });

    const seqTd = document.createElement("td");
    seqTd.textContent = entry.pitchId === bestId ? `★${entry.seqNum}` : String(entry.seqNum);

    const idTd = document.createElement("td");
    idTd.textContent = entry.pitchId.length > 10 ? entry.pitchId.slice(-10) : entry.pitchId;

    const tipTd = document.createElement("td");
    tipTd.className = "num tip-cell";
    tipTd.textContent = entry.tipKmh.toFixed(1);
    if (entry.accClipped || entry.gyroClipped) {
      const mark = document.createElement("span");
      mark.className = "clip-dot";
      mark.textContent = "⚠";
      mark.title = "Clipped (relative reference)";
      tipTd.appendChild(mark);
    }

    const handTd = document.createElement("td");
    handTd.className = "num hand-cell";
    handTd.textContent = entry.handKmh.toFixed(1);

    const armTd = document.createElement("td");
    armTd.className = "num";
    armTd.textContent = `${entry.armAngleDeg.toFixed(1)}°`;

    tr.append(seqTd, idTd, tipTd, handTd, armTd);
    tbody.appendChild(tr);
  }
}

function clearHistory(): void {
  history = [];
  allPitches = [];
  bestPitch = null;
  totalCount = 0;
  selectedOverlayId = null;

  el.latestPitchId.textContent = "WAITING FOR PITCH";
  el.clipTag.hidden = true;
  el.metricTip.textContent = "--.-";
  el.metricBestTip.textContent = "--.-";
  el.metricBestDelta.textContent = "Δ --";
  el.metricBestDelta.classList.remove("is-best");
  el.metricTipSd.textContent = "SD --";
  el.metricHand.textContent = "--.-";
  el.metricGyro.textContent = "----";
  el.metricArm.textContent = "--.-";
  el.metricArmSd.textContent = "SD --";
  el.armIndicator.style.left = "50%";

  updateDiscardBadge(null);
  renderHistory();
  drawWaveform();
}

function exportCsv(): void {
  if (allPitches.length === 0) return;
  const header = "seq,pitch_id,tip_kmh,hand_kmh,peak_gyro_dps,arm_angle_deg,acc_clipped,gyro_clipped\n";
  const rows = allPitches
    .map(
      (p) =>
        `${p.seqNum},${p.pitchId},${p.tipKmh.toFixed(2)},${p.handKmh.toFixed(2)},${p.peakGyroDps.toFixed(1)},${p.armAngleDeg.toFixed(1)},${p.accClipped},${p.gyroClipped}`,
    )
    .join("\n");
  const blob = new Blob([header + rows + "\n"], { type: "text/csv;charset=utf-8;" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = `kml_pitches_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, "-")}.csv`;
  a.click();
  URL.revokeObjectURL(url);
}

function stopStatusTimer(): void {
  if (statusTimer !== null) {
    window.clearInterval(statusTimer);
    statusTimer = null;
  }
}

async function disconnectAll(): Promise<void> {
  stopStatusTimer();
  if (wsBridge) {
    wsBridge.disconnect();
    wsBridge = null;
  }
  if (activeSensor) {
    const s = activeSensor;
    activeSensor = null;
    activeBleSensor = null;
    await s.disconnect().catch(() => {});
  }
  setConnUi(false, "DISCONNECTED");
  setSensorUi(false, "NO SENSOR", 0, 100, 0);
  updateConnectButton();
}

async function runSensorStream(sensor: SensorSource, modeLabel: string): Promise<void> {
  analyzer = buildAnalyzer();
  activeSensor = sensor;
  updateConnectButton();
  setConnUi(true, modeLabel);

  statusTimer = window.setInterval(() => {
    const st = sensor.stats();
    setSensorUi(st.connected, st.sensorId, st.effectiveHz, st.configuredHz, st.droppedPackets);
  }, 500);

  try {
    for await (const sample of sensor.stream()) {
      const ev = analyzer.process(sample);
      if (!ev) continue;
      if (ev.kind === "pitch") {
        recordPitch(convertSiResult(ev));
      } else {
        updateDiscardBadge(ev.reason);
      }
    }
    const finalSt = sensor.stats();
    setSensorUi(false, finalSt.sensorId, finalSt.effectiveHz, finalSt.configuredHz, finalSt.droppedPackets);
  } catch (err) {
    if (err instanceof SensorDisconnected) {
      setConnUi(false, "BLE DROPPED", true);
    } else {
      setBanner(err instanceof Error ? err.message : String(err));
      setConnUi(false, "ERROR");
    }
  } finally {
    stopStatusTimer();
    if (activeSensor === sensor) {
      activeSensor = null;
      activeBleSensor = null;
      updateConnectButton();
    }
  }
}

async function startBle(): Promise<void> {
  if (activeSensor) {
    await disconnectAll();
    return;
  }
  if (!isWebBluetoothSupported()) {
    refreshPlatformBanner();
    return;
  }
  setBanner(null);
  setConnUi(false, "PAIRING BLE...", true);
  const sensor = new Wt9011WebBleSensor(new WebBluetoothTransport(), buildWtConfig());
  try {
    await sensor.connect();
    activeBleSensor = sensor;
    refreshPlatformBanner();
    void runSensorStream(sensor, "WEB BLE DIRECT");
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err);
    if (!/cancelled|canceled/i.test(msg)) {
      setBanner(msg);
    }
    setConnUi(false, "DISCONNECTED");
    updateConnectButton();
  }
}

function startWs(): void {
  if (wsBridge) {
    void disconnectAll();
    return;
  }
  setBanner(null);
  const bridge = new WebSocketBridge(settings.wsUrl, {
    onWsState: (connected, label) => setConnUi(connected, label),
    onStatus: (msg: StatusMessage) => {
      setSensorUi(msg.connected, msg.sensor_id, msg.effective_hz, msg.configured_hz, msg.dropped_packets);
      updateDiscardBadge(msg.last_discard_reason);
    },
    onPitch: (msg: PitchResultMessage) => {
      totalCount += 1;
      recordPitch({
        seqNum: totalCount,
        pitchId: msg.pitch_id,
        tipKmh: msg.metrics.tip_speed_kmh,
        handKmh: msg.metrics.hand_speed_kmh,
        peakGyroDps: msg.metrics.peak_gyro_dps,
        armAngleDeg: msg.metrics.arm_angle_deg,
        accClipped: Boolean(msg.quality?.acc_clipped),
        gyroClipped: Boolean(msg.quality?.gyro_clipped),
        waveform: msg.waveform,
      });
    },
  });
  wsBridge = bridge;
  updateConnectButton();
  bridge.connect();
}

async function handleReplayFile(file: File): Promise<void> {
  await disconnectAll();
  const text = await file.text();
  const sensor = new JsonlReplaySensor(text, file.name, buildWtConfig(), 1.0);
  await sensor.connect();
  void runSensorStream(sensor, "JSONL REPLAY");
}

function openSettings(): void {
  el.setModeSelect.value = settings.discardOnClipping ? "strict" : "relative";
  el.setMounting.value = settings.mountingPreset;
  el.setOffX.value = settings.accOffsetMS2[0].toFixed(3);
  el.setOffY.value = settings.accOffsetMS2[1].toFixed(3);
  el.setOffZ.value = settings.accOffsetMS2[2].toFixed(3);
  el.setRx.value = settings.rHandM[0].toFixed(3);
  el.setRy.value = settings.rHandM[1].toFixed(3);
  el.setRz.value = settings.rHandM[2].toFixed(3);
  el.setAccTrig.value = String(settings.accTriggerMS2);
  el.setGyroTrig.value = String(settings.gyroTriggerRadS);
  el.setWsUrl.value = settings.wsUrl;
  el.calibStatus.textContent = activeBleSensor
    ? "Keep sensor flat (+Z up) and tap Calibrate."
    : "Connect via BLE to run 1-tap flat calibration.";
  el.calibBtn.disabled = !activeBleSensor;
  el.settingsModal.hidden = false;
}

function applySettingsFromModal(): void {
  const num = (inp: HTMLInputElement, fallback: number) => {
    const v = Number(inp.value);
    return Number.isFinite(v) ? v : fallback;
  };
  const nextOffset: [number, number, number] = [
    num(el.setOffX, settings.accOffsetMS2[0]),
    num(el.setOffY, settings.accOffsetMS2[1]),
    num(el.setOffZ, settings.accOffsetMS2[2]),
  ];
  const isCalibrated =
    settings.offsetCalibrated || nextOffset[0] !== 0 || nextOffset[1] !== 0 || nextOffset[2] !== 0;
  settings = {
    discardOnClipping: el.setModeSelect.value === "strict",
    mountingPreset: el.setMounting.value as MountingPreset,
    accOffsetMS2: nextOffset,
    offsetCalibrated: isCalibrated,
    rHandM: [
      num(el.setRx, settings.rHandM[0]),
      num(el.setRy, settings.rHandM[1]),
      num(el.setRz, settings.rHandM[2]),
    ],
    accTriggerMS2: Math.max(10, num(el.setAccTrig, settings.accTriggerMS2)),
    gyroTriggerRadS: Math.max(1, num(el.setGyroTrig, settings.gyroTriggerRadS)),
    wsUrl: el.setWsUrl.value.trim() || settings.wsUrl,
  };
  saveSettings(settings);
  analyzer.updateConfig({
    discardOnClipping: settings.discardOnClipping,
    rHandM: settings.rHandM,
    accTriggerMS2: settings.accTriggerMS2,
    gyroTriggerRadS: settings.gyroTriggerRadS,
  });
  activeBleSensor?.updateConfig({
    accOffsetMS2: settings.accOffsetMS2,
    pcbToBodyRotation: presetToRotation(settings.mountingPreset),
  });
  refreshPlatformBanner();
  el.settingsModal.hidden = true;
}

function runFlatCalibration(): void {
  const sensor = activeBleSensor;
  if (!sensor) return;
  const samples: Vec3[] = [];
  el.calibBtn.disabled = true;
  el.calibStatus.textContent = "Sampling flat rest for 1.0 s...";
  sensor.setRawAccListener((accRawSi) => {
    samples.push(accRawSi);
  });
  window.setTimeout(() => {
    sensor.setRawAccListener(null);
    el.calibBtn.disabled = false;
    if (samples.length < 20) {
      el.calibStatus.textContent = `Not enough samples (${samples.length}). Try again.`;
      return;
    }
    const n = samples.length;
    const meanX = samples.reduce((a, v) => a + v[0], 0) / n;
    const meanY = samples.reduce((a, v) => a + v[1], 0) / n;
    const meanZ = samples.reduce((a, v) => a + v[2], 0) / n;
    el.setOffX.value = meanX.toFixed(3);
    el.setOffY.value = meanY.toFixed(3);
    el.setOffZ.value = (meanZ - G_M_S2).toFixed(3);
    settings = { ...settings, offsetCalibrated: true };
    el.calibStatus.textContent = `Calibrated from ${n} samples! Click Save to apply.`;
  }, 1000);
}

// Wire events
el.modeBle.addEventListener("click", () => setMode("ble"));
el.modeWs.addEventListener("click", () => setMode("ws"));
el.modeReplay.addEventListener("click", () => setMode("replay"));

el.connectBtn.addEventListener("click", () => {
  if (mode === "ble") void startBle();
  else if (mode === "ws") startWs();
  else el.replayFileInput.click();
});

el.replayFileInput.addEventListener("change", () => {
  const file = el.replayFileInput.files?.[0];
  if (file) void handleReplayFile(file);
  el.replayFileInput.value = "";
});

el.overlayModeBtn.addEventListener("click", () => {
  selectedOverlayId = null;
  overlayMode = overlayMode === "prev" ? "best" : "prev";
  el.overlayModeBtn.textContent = `OVERLAY: ${overlayMode.toUpperCase()}`;
  renderHistory();
  drawWaveform();
});

el.clearHistoryBtn.addEventListener("click", clearHistory);
el.exportCsvBtn.addEventListener("click", exportCsv);
el.settingsBtn.addEventListener("click", openSettings);
el.settingsCloseBtn.addEventListener("click", () => {
  el.settingsModal.hidden = true;
});
el.settingsSaveBtn.addEventListener("click", applySettingsFromModal);
el.calibBtn.addEventListener("click", runFlatCalibration);

el.settingsModal.addEventListener("click", (ev) => {
  if (ev.target === el.settingsModal) el.settingsModal.hidden = true;
});

if (typeof ResizeObserver !== "undefined") {
  new ResizeObserver(() => drawWaveform()).observe(el.canvasWrap);
} else {
  window.addEventListener("resize", () => drawWaveform());
}

// Initialize mode UI & register PWA service worker
syncModeButtons();
updateConnectButton();
refreshPlatformBanner();
drawWaveform();

if ("serviceWorker" in navigator && window.location.protocol.startsWith("http")) {
  navigator.serviceWorker.register("./sw.js").catch(() => {});
}
void lastDiscardReason;
