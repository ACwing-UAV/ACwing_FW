/**
 * The two ways of a firmware to the drone. Both can go away and come back: the cable is pulled, the phone moves off, the
 * drone restarts. `ready()` gives a port that works now, or throws "offline": the session asks again.
 */
import { drone } from "../link/drone";
import { grantedFcPort, pickFcPort } from "../link/serialTransport";
import type { Transport } from "../link/transport";
import { BleLogPort, UsbLogPort } from "../log/ports";
import { logsSession } from "../log/session";
import { encodeCmdFrame } from "../protocol/commands";
import { SimUsbTransport } from "../sim/simUsbTransport";
import { FwError, type FwPort } from "./client";

export interface FwLink {
  ready(): Promise<FwPort>;
  /** the link may be missing for so long without an alarm */
  patience(ms: number): void;
  close(): Promise<void>;
}

class BlePort extends BleLogPort implements FwPort {
  block(bytes: Uint8Array) {
    return this.d.sendBlock(bytes);
  }
}

class UsbPort extends UsbLogPort implements FwPort {
  block(bytes: Uint8Array) {
    return this.transport.write(encodeCmdFrame(bytes));
  }
}

/** through the flight session, which opens the link again by itself */
export class BleLink implements FwLink {
  async ready() {
    const { link } = drone.getSnapshot();
    if (link !== "connected" && link !== "lost") throw new FwError("offline");
    return new BlePort();
  }
  patience(ms: number) {
    drone.waitForDrone(ms);
  }
  async close() {
    drone.waitForDrone(0);
  }
}

/** its own connection to the USB port. The browser asks for the port once, then the same one is opened again */
export class UsbLink implements FwLink {
  private port: UsbPort | null = null;

  constructor(private sim = false) {}

  /** the first time, on a click: with the port picker of the browser if needed */
  async pick() {
    await logsSession.disconnectUsb();                   // the port opens once only
    if (drone.getSnapshot().transport === "usb") await drone.disconnect();
    await this.use(this.sim ? new SimUsbTransport() : (await grantedFcPort()) ?? (await pickFcPort()));
  }

  async ready() {
    if (this.port && !this.port.isClosed) return this.port;
    const t = this.sim ? new SimUsbTransport() : await grantedFcPort();
    if (!t) throw new FwError("offline");
    try {
      return await this.use(t);
    } catch {
      throw new FwError("offline");
    }
  }

  private async use(t: Transport) {
    const p = new UsbPort(t);
    await p.open(() => { if (this.port === p) this.port = null; void p.close().catch(() => undefined); });
    return (this.port = p);
  }

  patience() { /* nothing watches this link */ }

  async close() {
    const p = this.port;
    this.port = null;
    await p?.close();
  }
}
