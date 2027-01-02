/**
 * Simulator transport: the SimDrone frames are concatenated and cut into
 * 20-byte "notifications" (ATT MTU 23, the worst case), exactly like the BLE
 * TX thread of the firmware, so the app always goes through the real parser.
 */
import type { Transport } from "../link/transport";
import { SimDrone, type SimModel } from "./simDrone";

let latest: WeakRef<SimDrone> | null = null;
/** The drone of the most recent BLE simulator, so the simulated USB link sees the same logs. */
export const lastSimDrone = () => latest?.deref() ?? null;

export class SimTransport implements Transport {
  readonly kind = "sim" as const;
  readonly drone: SimDrone;
  private timer: ReturnType<typeof setInterval> | null = null;
  private pending: number[] = [];
  private last = 0;
  private onClose: ((reason: string) => void) | null = null;
  private downUntil = 0;

  /** own: a drone for a try-out, not the one that the simulated USB cable finds */
  constructor(model: SimModel, private chunk = 20, own = false) {
    this.drone = new SimDrone(model);
    if (own) return;
    latest = new WeakRef(this.drone);
    // development builds: the simulated drone is reachable from the console (window.acwingSim), e.g. to drain its battery
    if (import.meta.env?.DEV && typeof window !== "undefined") { (window as unknown as { acwingSim: SimDrone }).acwingSim = this.drone; (window as unknown as { acwingSimLink: SimTransport }).acwingSimLink = this; }
  }

  get deviceName() {
    return `${this.drone.name} (simulator)`;
  }

  async open(onData: (chunk: Uint8Array) => void, onClose?: (reason: string) => void, onWritable?: () => void) {
    if (Date.now() < this.downUntil) throw new Error("drone not reachable");   // outage(): still off
    if (this.timer) clearInterval(this.timer);
    this.onClose = onClose ?? null;
    onWritable?.();
    this.drone.onSubscribe();
    this.last = performance.now();
    this.timer = setInterval(() => {
      this.fly();
      for (const f of this.drone.drain()) for (const b of f) this.pending.push(b);
      // deliver in MTU-sized pieces that ignore frame boundaries
      const all = Uint8Array.from(this.pending);
      this.pending = [];
      for (let i = 0; i < all.length; i += this.chunk) onData(all.slice(i, i + this.chunk));
    }, 20);
  }

  private fly() {
    const now = performance.now();
    this.drone.tick(Math.min(0.1, (now - this.last) / 1000));
    this.last = now;
  }

  /** Development and tests: this many next writes are lost and never return, as on a phone whose Bluetooth hangs. */
  stuckWrites = 0;

  async write(bytes: Uint8Array) {
    if (this.stuckWrites > 0) {
      this.stuckWrites--;
      return new Promise<void>(() => undefined);
    }
    // a little radio latency, as on a real link
    setTimeout(() => this.drone.command(bytes), 15);
  }

  async close() {
    if (this.timer) clearInterval(this.timer);
    this.timer = null;
  }

  /** Simulates a lost link: it closes now, open() fails for `ms`. The drone flies on without the app (its failsafe
   *  runs) until the link is opened again or the session ends. */
  outage(ms: number) {
    this.downUntil = Date.now() + ms;
    void this.close();
    this.timer = setInterval(() => { this.fly(); this.drone.drain(); }, 20);
    this.onClose?.("disconnected");
  }

  async rssi() {
    return -61;
  }

  async mtu() {
    return this.chunk + 3;
  }
}
