/**
 * WebSocket bridge client for connecting to the local Python backend (schema_version = 1).
 */

export interface StatusMessage {
  schema_version: 1;
  type: "status";
  timestamp: number;
  connected: boolean;
  sensor_id: string;
  configured_hz: number;
  effective_hz: number;
  dropped_packets: number;
  last_discard_reason: string | null;
}

export interface PitchResultMessage {
  schema_version: 1;
  type: "pitch_result";
  pitch_id: string;
  timestamp: number;
  sample_rate_hz: number;
  metrics: {
    hand_speed_kmh: number;
    tip_speed_kmh: number;
    peak_gyro_dps: number;
    arm_angle_deg: number;
  };
  release_vector_world: [number, number, number];
  quality?: {
    acc_clipped: boolean;
    gyro_clipped: boolean;
  };
  waveform: {
    t_s: number[];
    acc_norm_g: number[];
    gyro_norm_dps: number[];
  };
}

export interface WsBridgeCallbacks {
  onWsState: (connected: boolean, label: string) => void;
  onStatus: (msg: StatusMessage) => void;
  onPitch: (msg: PitchResultMessage) => void;
}

const RECONNECT_DELAYS_MS = [1000, 2000, 3000, 5000];

export class WebSocketBridge {
  private readonly url: string;
  private readonly callbacks: WsBridgeCallbacks;
  private ws: WebSocket | null = null;
  private attempt = 0;
  private timer: number | null = null;
  private closedByUser = false;

  constructor(url: string, callbacks: WsBridgeCallbacks) {
    this.url = url;
    this.callbacks = callbacks;
  }

  connect(): void {
    this.closedByUser = false;
    this.openSocket();
  }

  private openSocket(): void {
    if (this.closedByUser) return;
    this.callbacks.onWsState(false, "WS CONNECTING");
    let ws: WebSocket;
    try {
      ws = new WebSocket(this.url);
    } catch {
      this.scheduleReconnect();
      return;
    }
    this.ws = ws;

    ws.addEventListener("open", () => {
      this.attempt = 0;
      this.callbacks.onWsState(true, "LOCAL WS CONNECTED");
    });

    ws.addEventListener("message", (ev) => {
      if (typeof ev.data !== "string") return;
      let msg: unknown;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (!msg || typeof msg !== "object") return;
      const rec = msg as Record<string, unknown>;
      if (rec.schema_version !== 1) return;
      if (rec.type === "status") this.callbacks.onStatus(rec as unknown as StatusMessage);
      else if (rec.type === "pitch_result") this.callbacks.onPitch(rec as unknown as PitchResultMessage);
    });

    ws.addEventListener("close", () => {
      if (this.ws === ws) this.ws = null;
      if (!this.closedByUser) this.scheduleReconnect();
    });

    ws.addEventListener("error", () => {
      ws.close();
    });
  }

  private scheduleReconnect(): void {
    if (this.timer !== null || this.closedByUser) return;
    const delay = RECONNECT_DELAYS_MS[Math.min(this.attempt, RECONNECT_DELAYS_MS.length - 1)];
    this.attempt += 1;
    this.callbacks.onWsState(false, `WS RETRY IN ${Math.round(delay / 1000)}s`);
    this.timer = window.setTimeout(() => {
      this.timer = null;
      this.openSocket();
    }, delay);
  }

  disconnect(): void {
    this.closedByUser = true;
    if (this.timer !== null) {
      window.clearTimeout(this.timer);
      this.timer = null;
    }
    if (this.ws) {
      const ws = this.ws;
      this.ws = null;
      ws.close();
    }
  }
}
