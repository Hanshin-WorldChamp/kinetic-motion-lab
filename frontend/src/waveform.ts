/**
 * HiDPI Canvas dual-axis waveform renderer (Acc in g, Gyro in deg/s).
 */

export interface WaveformSeries {
  t_s: number[];
  acc_norm_g: number[];
  gyro_norm_dps: number[];
}

export interface WaveformRenderOptions {
  latest: WaveformSeries | null;
  overlay: WaveformSeries | null;
  overlayLabel: string;
}

const COLOR_BG = "#0D1014";
const COLOR_GRID = "rgba(132, 146, 166, 0.16)";
const COLOR_AXIS = "#8492A6";
const COLOR_ACC = "#FFB000";
const COLOR_ACC_GHOST = "rgba(255, 176, 0, 0.30)";
const COLOR_GYRO = "#00F0FF";
const COLOR_GYRO_GHOST = "rgba(0, 240, 255, 0.28)";

function niceMax(val: number, minFloor: number): number {
  const v = Math.max(val * 1.12, minFloor);
  const mag = Math.pow(10, Math.floor(Math.log10(v)));
  const norm = v / mag;
  if (norm <= 1) return 1 * mag;
  if (norm <= 2) return 2 * mag;
  if (norm <= 2.5) return 2.5 * mag;
  if (norm <= 5) return 5 * mag;
  return 10 * mag;
}

function drawSeries(
  ctx: CanvasRenderingContext2D,
  tArr: number[],
  yArr: number[],
  maxT: number,
  maxY: number,
  plot: { left: number; top: number; w: number; h: number },
  stroke: string,
  lineWidth: number,
  dashed: boolean,
): void {
  if (tArr.length < 2 || yArr.length < 2) return;
  ctx.save();
  ctx.strokeStyle = stroke;
  ctx.lineWidth = lineWidth;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  if (dashed) ctx.setLineDash([5, 5]);
  ctx.beginPath();
  const len = Math.min(tArr.length, yArr.length);
  for (let i = 0; i < len; i++) {
    const x = plot.left + (tArr[i] / maxT) * plot.w;
    const y = plot.top + plot.h - (Math.max(0, yArr[i]) / maxY) * plot.h;
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();
  ctx.restore();
}

export function renderWaveformCanvas(
  canvas: HTMLCanvasElement,
  wrap: HTMLElement,
  emptyEl: HTMLElement,
  overlayLegendEl: HTMLElement,
  opts: WaveformRenderOptions,
): void {
  const rect = wrap.getBoundingClientRect();
  const width = Math.max(10, Math.floor(rect.width));
  const height = Math.max(10, Math.floor(rect.height));
  const dpr = window.devicePixelRatio || 1;

  if (canvas.width !== Math.floor(width * dpr) || canvas.height !== Math.floor(height * dpr)) {
    canvas.width = Math.floor(width * dpr);
    canvas.height = Math.floor(height * dpr);
  }

  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = COLOR_BG;
  ctx.fillRect(0, 0, width, height);

  if (!opts.latest || opts.latest.t_s.length < 2) {
    emptyEl.style.display = "flex";
    overlayLegendEl.textContent = "";
    return;
  }
  emptyEl.style.display = "none";
  overlayLegendEl.textContent = opts.overlay ? opts.overlayLabel : "";

  const pad = { top: 18, right: 56, bottom: 28, left: 46 };
  const plot = {
    left: pad.left,
    top: pad.top,
    w: Math.max(10, width - pad.left - pad.right),
    h: Math.max(10, height - pad.top - pad.bottom),
  };

  const wf = opts.latest;
  const owf = opts.overlay;
  const maxT = Math.max(
    wf.t_s[wf.t_s.length - 1] || 1,
    owf && owf.t_s.length ? owf.t_s[owf.t_s.length - 1] : 0,
    0.5,
  );
  const maxAcc = niceMax(Math.max(...wf.acc_norm_g, ...(owf ? owf.acc_norm_g : [0])), 5);
  const maxGyro = niceMax(Math.max(...wf.gyro_norm_dps, ...(owf ? owf.gyro_norm_dps : [0])), 500);

  ctx.font = '11px -apple-system, BlinkMacSystemFont, "SF Pro Text", sans-serif';
  ctx.strokeStyle = COLOR_GRID;
  ctx.lineWidth = 1;

  const rows = 4;
  for (let i = 0; i <= rows; i++) {
    const y = plot.top + (plot.h * i) / rows;
    ctx.beginPath();
    ctx.moveTo(plot.left, y);
    ctx.lineTo(plot.left + plot.w, y);
    ctx.stroke();

    ctx.fillStyle = COLOR_ACC;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    ctx.fillText(`${(maxAcc * (1 - i / rows)).toFixed(0)}g`, plot.left - 8, y);

    ctx.fillStyle = COLOR_GYRO;
    ctx.textAlign = "left";
    ctx.fillText((maxGyro * (1 - i / rows)).toFixed(0), plot.left + plot.w + 8, y);
  }

  const cols = 4;
  ctx.fillStyle = COLOR_AXIS;
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (let i = 0; i <= cols; i++) {
    const x = plot.left + (plot.w * i) / cols;
    ctx.beginPath();
    ctx.moveTo(x, plot.top);
    ctx.lineTo(x, plot.top + plot.h);
    ctx.stroke();
    ctx.fillText(`${((maxT * i) / cols).toFixed(2)}s`, x, plot.top + plot.h + 7);
  }

  if (owf) {
    drawSeries(ctx, owf.t_s, owf.acc_norm_g, maxT, maxAcc, plot, COLOR_ACC_GHOST, 1.8, true);
    drawSeries(ctx, owf.t_s, owf.gyro_norm_dps, maxT, maxGyro, plot, COLOR_GYRO_GHOST, 1.8, true);
  }
  drawSeries(ctx, wf.t_s, wf.acc_norm_g, maxT, maxAcc, plot, COLOR_ACC, 2.3, false);
  drawSeries(ctx, wf.t_s, wf.gyro_norm_dps, maxT, maxGyro, plot, COLOR_GYRO, 2.5, false);
}
