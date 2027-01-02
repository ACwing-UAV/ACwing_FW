/**
 * Flies a program (ADR 0033): one order at a time, the next one when the drone says that it is done. The drone flies the
 * whole order by itself, so a slow link makes the program slower, not the flight worse.
 *
 * It begins with the drone in the air, hovering, and the sticks of the page at rest. It never arms, never takes control back
 * and never starts again by itself: whatever ends the guided mode of the drone ends the program.
 *
 * Lost messages: the command layer repeats an order with the same seq. If the "done" is lost, the order is sent again with
 * the same id: the drone does not fly it twice, and says again that it is done.
 */
import { CommandError, type Drone, type EventEntry } from "../link/drone";
import type { GuidedOrder } from "../protocol/commands";
import { AckResult, ArmState, AutoAction, EventCode, FF, FT } from "../protocol/ids";
import { decodeFrame } from "../protocol/messages";
import { V_DEFAULT } from "./motion";
import { duration, TooLong, walk, type Order, type Program } from "./program";
import { Track } from "./track";

/** why a program ended. 1 to 5: reasons of the drone (PV2_GUIDED_*) */
export type End =
  | "done" | "hangs" | "user" | "land" | "link" | "tooLong"
  | "sticks" | "other" | "position" | "stuck"
  | { refused: number };
const WHY: Record<number, End> = { 1: "user", 2: "sticks", 3: "other", 4: "position", 5: "stuck" };

export interface RunState {
  /** starting: the drone has not allowed it yet. landing: the program asked for it */
  phase: "starting" | "running" | "landing" | "ended";
  order: Order | null;
  /** orders begun */
  n: number;
  end: End | null;
}

/** after the time that the order should take */
const ASK_AGAIN_MS = 4000;
const BUSY_MS = 300;
/** the height reached by the take-off is good enough */
const SAME_H = 0.12;
/** FLIGHT frames after the answer of the drone before its state counts: the ones on the way are older */
const FRAMES = 2;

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

export class Runner {
  private s: RunState = { phase: "starting", order: null, n: 0, end: null };
  private listeners = new Set<() => void>();
  private orders: Generator<Order, void, void>;
  private id = 0;
  private waiting: GuidedOrder | null = null;
  private timer: ReturnType<typeof setTimeout> | undefined;
  private frames = -Infinity;
  private off: (() => void)[] = [];
  readonly track: Track;

  constructor(private d: Drone, program: Program, readonly radiusM: number) {
    this.orders = walk(program, { battery: () => d.getSnapshot().power?.pct ?? 0, height: () => this.height });
    this.track = new Track(d.getSnapshot().flight?.headingDeg ?? 0);
  }

  subscribe = (fn: () => void) => { this.listeners.add(fn); return () => { this.listeners.delete(fn); }; };
  getSnapshot = () => this.s;
  private set(p: Partial<RunState>) { this.s = { ...this.s, ...p }; this.listeners.forEach((l) => l()); }
  private get height() { return this.d.getSnapshot().flight?.altRelM ?? 0; }
  private get over() { return this.s.phase === "ended"; }

  async start() {
    this.off = [this.d.onEvent((e) => this.event(e)), this.d.onFrame((type, p) => this.frame(type, p)), this.d.subscribe(() => { if (this.d.getSnapshot().link === "idle") this.finish("link"); })];
    try {
      await this.d.guided(true, this.radiusM);
    } catch (e) {
      if (!this.over) this.finish(e instanceof CommandError && typeof e.result === "number" ? { refused: e.reason } : "link");
      return;
    }
    if (this.over) { void this.d.guided(false).catch(() => undefined); return; }   // stopped meanwhile
    this.frames = 0;
    this.set({ phase: "running" });
    this.next();
  }

  /** The pilot, or the page that closes. The drone hovers. */
  stop() {
    if (this.over) return;
    const landing = this.s.phase === "landing";
    this.finish("user");
    // the mode may already be over in the drone: then this answers OK and does nothing, and the drone hovers as it did
    if (!landing) void this.d.guided(false).catch(() => undefined);
  }

  /** The pilot wants it down, here. */
  land() {
    this.finish("land");
    return this.d.land();
  }

  private finish(end: End) {
    if (this.over) return;
    clearTimeout(this.timer);
    this.waiting = null;
    this.set({ phase: "ended", end, order: null });
    this.off.forEach((f) => f());
    this.off = [];
  }

  private next() {
    clearTimeout(this.timer);
    this.waiting = null;
    let r;
    try {
      r = this.orders.next();
    } catch (e) {
      this.finish("tooLong");
      void this.d.guided(false).catch(() => undefined);
      if (!(e instanceof TooLong)) throw e;
      return;
    }
    if (r.done) {
      this.finish("hangs");
      void this.d.guided(false).catch(() => undefined);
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
        void this.d.guided(false).catch(() => undefined);
      }
      // no reason: the mode is over, its event or the next FLIGHT tells why. No answer: asked again
    });
  }

  private event(e: EventEntry) {
    if (this.s.phase === "starting") return;
    if (e.code === EventCode.GUIDED_DONE && this.waiting && e.arg === this.id) this.next();
    else if (e.code === EventCode.GUIDED_ENDED && this.s.phase === "running") this.finish(WHY[e.arg >> 8] ?? "other");
  }

  private frame(type: number, p: Uint8Array) {
    if (type === FT.NAV) {
      const d = decodeFrame(type, p);
      if (d?.type === FT.NAV) this.track.nav(d.msg.velNed, Date.now());
      return;
    }
    if (type !== FT.FLIGHT) return;
    const d = decodeFrame(type, p);
    if (d?.type !== FT.FLIGHT) return;
    const f = d.msg;
    this.track.turn(f.headingDeg);
    if (++this.frames < FRAMES) return;
    const down = f.arm !== ArmState.ARMED || !(f.flags & FF.IN_AIR);
    if (this.s.phase === "landing") { if (down) this.finish("done"); return; }
    if (this.s.phase === "running" && f.auto !== AutoAction.GUIDED) this.finish("other");
  }
}

/* ---- the program in the air now: the page shows it, the bar of the motor stop can end it ---- */
let current: Runner | null = null;
const watchers = new Set<() => void>();
export const flying = {
  subscribe: (fn: () => void) => { watchers.add(fn); return () => { watchers.delete(fn); }; },
  get: () => current,
  set(r: Runner | null) { current = r; watchers.forEach((w) => w()); },
};
