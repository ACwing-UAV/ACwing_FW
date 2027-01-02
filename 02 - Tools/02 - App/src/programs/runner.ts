/**
 * Flies a program (ADR 0033): one order at a time, the next one when the drone says that it is done. The drone flies the
 * whole order by itself, so a slow link makes the program slower, not the flight worse. The rest is in guided.ts.
 *
 * Lost messages: the command layer repeats an order with the same seq. If the "done" is lost, the order is sent again with
 * the same id: the drone does not fly it twice, and says again that it is done.
 */
import { CommandError, type Drone } from "../link/drone";
import type { GuidedOrder } from "../protocol/commands";
import { AckResult } from "../protocol/ids";
import { GuidedFlight, type End, type FlightState } from "./guided";
import { V_DEFAULT } from "./motion";
import { duration, TooLong, walk, type Order, type Program } from "./program";

export interface RunState extends FlightState {
  order: Order | null;
  /** orders begun */
  n: number;
}

/** after the time that the order should take */
const ASK_AGAIN_MS = 4000;
const BUSY_MS = 300;
/** the height reached by the take-off is good enough */
const SAME_H = 0.12;

const SIGN = { forward: [1, 0, 0], back: [-1, 0, 0], left: [0, 1, 0], right: [0, -1, 0], up: [0, 0, 1], down: [0, 0, -1] } as const;

/** the bytes of an order; null: nothing to send */
export function toMove(o: Order, height: number): GuidedOrder | null {
  const none = { fwd: 0, left: 0, up: 0, turn: 0, v: V_DEFAULT };
  if (o.op === "move") {
    const [f, l, u] = SIGN[o.dir];
    return { ...none, fwd: f * o.m, left: l * o.m, up: u * o.m, v: o.v };
  }
  if (o.op === "turn") return { ...none, turn: o.side === "left" ? o.deg : -o.deg };
  if (o.op === "takeoff" && Math.abs(o.h - height) > SAME_H) return { ...none, up: o.h - height };
  return null;
}

export class Runner extends GuidedFlight<RunState> {
  readonly stopText = "programs.stop";
  private orders: Generator<Order, void, void>;
  private id = 0;
  private waiting: GuidedOrder | null = null;
  private timer: ReturnType<typeof setTimeout> | undefined;

  constructor(d: Drone, program: Program, radiusM: number) {
    super(d, radiusM, { phase: "starting", order: null, n: 0, end: null });
    this.orders = walk(program, { battery: () => d.getSnapshot().power?.pct ?? 0, height: () => this.height });
  }

  async start() { if (await this.begin()) this.next(); }

  protected finish(end: End) {
    clearTimeout(this.timer);
    this.waiting = null;
    if (!this.over) this.set({ order: null });
    super.finish(end);
  }

  protected done(id: number) { if (this.waiting && id === this.id) this.next(); }

  private next() {
    clearTimeout(this.timer);
    this.waiting = null;
    let r;
    try {
      r = this.orders.next();
    } catch (e) {
      this.finish("tooLong");
      this.hover();
      if (!(e instanceof TooLong)) throw e;
      return;
    }
    if (r.done) {
      this.finish("hangs");
      this.hover();
      return;
    }
    const order = r.value;
    this.set({ order, n: this.s.n + 1 });
    if (order.op === "land") {
      this.set({ phase: "landing" });
      this.d.land().catch((e: unknown) => { if (!(e instanceof CommandError && e.result === "superseded")) this.finish("link"); });
      return;
    }
    if (order.op === "hover") { this.timer = setTimeout(() => this.next(), order.s * 1000); return; }
    const m = toMove(order, this.height);
    if (!m) { this.timer = setTimeout(() => this.next(), 0); return; }
    this.id = (this.id % 255) + 1;
    this.waiting = m;
    this.send(duration(order, { fwd: 0, right: 0, h: this.height, deg: 0 }) * 1000);
  }

  /** the order that waits, again with its id until the drone says that it is done */
  private send(expectedMs: number) {
    const id = this.id, m = this.waiting;
    if (!m) return;
    const again = (ms: number) => { clearTimeout(this.timer); this.timer = setTimeout(() => this.send(0), ms); };
    again(expectedMs * 1.5 + ASK_AGAIN_MS);
    this.d.move(id, m).catch((e: unknown) => {
      if (this.waiting !== m || this.over) return;
      if (!(e instanceof CommandError)) throw e;
      if (e.result === AckResult.BUSY) again(BUSY_MS);
      else if (typeof e.result === "number" && e.reason) {             // the drone says why: no order can follow
        this.finish({ refused: e.reason });
        this.hover();
      }
      // no reason: the mode is over, its event or the next FLIGHT tells why. No answer: asked again
    });
  }
}
