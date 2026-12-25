/** A byte pipe to one drone: BLE, USB (flight log only today), simulator for development. */
export interface Transport {
  readonly kind: "ble" | "sim" | "usb";
  readonly deviceName: string;
  /** Opens the link and starts delivering raw notification bytes. */
  open(onData: (chunk: Uint8Array) => void, onClose: (reason: string) => void): Promise<void>;
  /** Writes one command, without response where the link allows it: the ACK frame of the drone is the confirmation.
   *  Rejects after timeoutMs if the platform can tell; it may also never settle (WriteLane gives up by itself). */
  write(bytes: Uint8Array, timeoutMs?: number): Promise<void>;
  close(): Promise<void>;
  /** Signal strength seen by this device, dBm (null if the platform cannot read it). */
  rssi(): Promise<number | null>;
  /** ATT MTU in use, when the platform exposes it. */
  mtu(): Promise<number | null>;
}

export class LinkError extends Error {
  constructor(public code: "unsupported" | "denied" | "notFound" | "failed", message: string) {
    super(message);
  }
}
