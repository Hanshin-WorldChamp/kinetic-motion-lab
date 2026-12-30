/**
 * Abstract BLE transport layer separating browser Web Bluetooth from protocol decoding.
 *
 * Future Capacitor native app (iPadOS / Android) only needs a CapacitorBleTransport
 * implementing `BleTransport` (wrapping `@capacitor-community/bluetooth-le`) without
 * touching drivers, kinematics, or UI.
 */

export interface BleConnectOptions {
  readonly namePrefix: string;
  readonly serviceUuid: string;
  readonly notifyUuid: string;
  readonly writeUuid?: string;
}

export interface BleNotificationChunk {
  readonly tHostS: number;
  readonly bytes: Uint8Array;
}

export interface BleTransport {
  readonly isSupported: boolean;
  readonly deviceName: string;
  connect(
    options: BleConnectOptions,
    onNotification: (chunk: BleNotificationChunk) => void,
    onDisconnect: () => void,
  ): Promise<void>;
  disconnect(): Promise<void>;
  write?(bytes: Uint8Array): Promise<void>;
}

interface MinimalBluetoothCharacteristic {
  startNotifications(): Promise<MinimalBluetoothCharacteristic>;
  stopNotifications(): Promise<MinimalBluetoothCharacteristic>;
  writeValueWithoutResponse?(value: BufferSource): Promise<void>;
  addEventListener(type: "characteristicvaluechanged", listener: (ev: Event) => void): void;
  removeEventListener(type: "characteristicvaluechanged", listener: (ev: Event) => void): void;
  value?: DataView | null;
}

interface MinimalBluetoothService {
  getCharacteristic(uuid: string): Promise<MinimalBluetoothCharacteristic>;
}

interface MinimalBluetoothGatt {
  connected: boolean;
  connect(): Promise<MinimalBluetoothGatt>;
  disconnect(): void;
  getPrimaryService(uuid: string): Promise<MinimalBluetoothService>;
}

interface MinimalBluetoothDevice {
  name?: string;
  id: string;
  gatt?: MinimalBluetoothGatt;
  addEventListener(type: "gattserverdisconnected", listener: () => void): void;
  removeEventListener(type: "gattserverdisconnected", listener: () => void): void;
}

interface MinimalNavigatorBluetooth {
  requestDevice(options: {
    filters?: Array<{ namePrefix?: string; services?: string[] }>;
    optionalServices?: string[];
    acceptAllDevices?: boolean;
  }): Promise<MinimalBluetoothDevice>;
}

export function isWebBluetoothSupported(): boolean {
  return typeof navigator !== "undefined" && "bluetooth" in navigator && Boolean((navigator as Navigator & { bluetooth?: unknown }).bluetooth);
}

export class WebBluetoothTransport implements BleTransport {
  private device: MinimalBluetoothDevice | null = null;
  private notifyChar: MinimalBluetoothCharacteristic | null = null;
  private writeChar: MinimalBluetoothCharacteristic | null = null;
  private notifyListener: ((ev: Event) => void) | null = null;
  private disconnectListener: (() => void) | null = null;
  private closing = false;

  get isSupported(): boolean {
    return isWebBluetoothSupported();
  }

  get deviceName(): string {
    return this.device?.name || this.device?.id || "BLE Sensor";
  }

  async connect(
    options: BleConnectOptions,
    onNotification: (chunk: BleNotificationChunk) => void,
    onDisconnect: () => void,
  ): Promise<void> {
    if (!this.isSupported) {
      throw new Error(
        "Web Bluetooth is not supported in this browser. Use Chrome/Edge on macOS or Android, or Bluefy on iPad.",
      );
    }

    const bt = (navigator as Navigator & { bluetooth: MinimalNavigatorBluetooth }).bluetooth;
    this.closing = false;

    const device = await bt.requestDevice({
      filters: [{ namePrefix: options.namePrefix }, { services: [options.serviceUuid] }],
      optionalServices: [options.serviceUuid],
    });
    if (!device.gatt) {
      throw new Error("Selected BLE device does not expose a GATT server.");
    }

    const disconnectListener = () => {
      this.cleanupListeners();
      if (!this.closing) {
        onDisconnect();
      }
    };
    device.addEventListener("gattserverdisconnected", disconnectListener);
    this.device = device;
    this.disconnectListener = disconnectListener;

    const server = await device.gatt.connect();
    const service = await server.getPrimaryService(options.serviceUuid);
    const notifyChar = await service.getCharacteristic(options.notifyUuid);
    this.notifyChar = notifyChar;

    if (options.writeUuid) {
      try {
        this.writeChar = await service.getCharacteristic(options.writeUuid);
      } catch {
        this.writeChar = null;
      }
    }

    const notifyListener = (ev: Event) => {
      const target = ev.target as MinimalBluetoothCharacteristic | null;
      const view = target?.value;
      if (!view) return;
      // Copy safely using byteOffset & byteLength to handle shared ArrayBuffers
      const bytes = new Uint8Array(view.buffer.slice(view.byteOffset, view.byteOffset + view.byteLength));
      onNotification({ tHostS: performance.now() / 1000.0, bytes });
    };

    notifyChar.addEventListener("characteristicvaluechanged", notifyListener);
    this.notifyListener = notifyListener;
    await notifyChar.startNotifications();
  }

  async write(bytes: Uint8Array): Promise<void> {
    if (!this.writeChar?.writeValueWithoutResponse) {
      throw new Error("Write characteristic is unavailable.");
    }
    const copy = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
    await this.writeChar.writeValueWithoutResponse(copy);
  }

  private cleanupListeners(): void {
    if (this.notifyChar && this.notifyListener) {
      this.notifyChar.removeEventListener("characteristicvaluechanged", this.notifyListener);
    }
    if (this.device && this.disconnectListener) {
      this.device.removeEventListener("gattserverdisconnected", this.disconnectListener);
    }
    this.notifyListener = null;
    this.disconnectListener = null;
    this.notifyChar = null;
    this.writeChar = null;
  }

  async disconnect(): Promise<void> {
    this.closing = true;
    try {
      if (this.notifyChar && this.device?.gatt?.connected) {
        await this.notifyChar.stopNotifications().catch(() => {});
      }
    } finally {
      const gatt = this.device?.gatt;
      this.cleanupListeners();
      if (gatt?.connected) {
        gatt.disconnect();
      }
      this.device = null;
    }
  }
}
