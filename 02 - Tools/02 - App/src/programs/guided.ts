/**
 * What the flight of a program is for the app (ADR 0033), wherever its orders come from: the blocks (runner.ts) or a PC
 * (pc/pcFlight.ts). It asks the drone for the guided mode, follows it, and knows why it ended.
 *
 * It begins with the drone in the air, hovering, and the sticks of the page at rest. It never arms, never takes control back
 * and never starts again by itself: whatever ends the guided mode of the drone ends the program.
 */
import { CommandError, type Drone, type EventEntry } from "../link/drone";
import { ArmState, AutoAction, EventCode, FF, FT } from "../protocol/ids";
import { decodeFrame } from "../protocol/messages";
import { Track } from "./track";

/** why a program ended. user to stuck: reasons of the drone (PV2_GUIDED_*). silent, pc: only with a PC */
export type End =
  | "done" | "hangs" | "user" | "land" | "link" | "tooLong"
  | "sticks" | "other" | "position" | "stuck"
  | "silent" | "pc"
  | { refused: number };
const WHY: Record<number, End> = { 1: "user", 2: "sticks", 3: "other", 4: "position", 5: "stuck" };

/** starting: the drone has not allowed it yet. landing: the program asked for it */
export interface FlightState { phase: "starting" | "running" | "landing" | "ended"; end: End | null }

/** FLIGHT frames after the answer of the drone before its state counts: the ones on the way are older */
const FRAMES = 2;

export abstract class GuidedFlight<S extends FlightState> {
  private listeners = new Set<() => void>();
  private frames = -Infinity;
  private off: (() => void)[] = [];
  readonly track: Track;
  /** the text of the button that stops it */
  abstract readonly stopText: string;

  constructor(protected d: Drone, readonly radiusM: number, protected s: S) {
    this.track = new Track(d.getSnapshot().flight?.headingDeg ?? 0);
  }

  subscribe = (fn: () => void) => { this.listeners.add(fn); return () => { this.listeners.delete(fn); }; };
  getSnapshot = () => this.s;
  protected set(p: Partial<S>) { this.s = { ...this.s, ...p }; this.listeners.forEach((l) => l()); }
  protected get height() { return this.d.getSnapshot().flight?.altRelM ?? 0; }
  protected get over() { return this.s.phase === "ended"; }

  /** Asks for the permission of the drone. True: it runs. */
  protected async begin(): Promise<boolean> {
    this.off = [this.d.onEvent((e) => this.event(e)), this.d.onFrame((type, p) => this.frame(type, p)), this.d.subscribe(() => { if (this.d.getSnapshot().link === "idle") this.finish("link"); })];
    try {
      await this.d.guided(true, this.radiusM);
    } catch (e) {
      if (!this.over) this.finish(e instanceof CommandError && typeof e.result === "number" ? { refused: e.reason } : "link");
      return false;
    }
    if (this.over) { this.hover(); return false; }   // stopped meanwhile
    this.frames = 0;
    this.set({ phase: "running" } as Partial<S>);
    return true;
  }

  /** the mode may already be over in the drone: then this answers OK and does nothing, and the drone hovers as it did */
  protected hover() { void this.d.guided(false).catch(() => undefined); }

  /** The pilot, or the page that closes. The drone hovers. */
  stop() {
    if (this.over) return;
    const landing = this.s.phase === "landing";
    this.finish("user");
    if (!landing) this.hover();
  }

  /** The pilot wants it down, here. */
  land() {
    this.finish("land");
    return this.d.land();
  }

  protected finish(end: End) {
    if (this.over) return;
    this.set({ phase: "ended", end } as Partial<S>);
    this.off.forEach((f) => f());
    this.off = [];
  }

  /** the drone says that the order with this number is done */
  protected abstract done(id: number): void;

  private event(e: EventEntry) {
    if (this.s.phase === "starting") return;
    if (e.code === EventCode.GUIDED_DONE) this.done(e.arg);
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
export type AnyFlight = GuidedFlight<FlightState>;
let current: AnyFlight | null = null;
const watchers = new Set<() => void>();
export const flying = {
  subscribe: (fn: () => void) => { watchers.add(fn); return () => { watchers.delete(fn); }; },
  get: () => current,
  set(r: AnyFlight | null) { current = r; watchers.forEach((w) => w()); },
};
