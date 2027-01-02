/**
 * The drone while a PC has the control (ADR 0035). The orders of a program pass only here, and only between the slide of
 * the pilot and whatever ends the guided mode: move, speed, land, hover. Everything else is refused, as in the simulator
 * (sitl_gateway.c). The PC gives no permission to itself, and a PC that comes back after a silence has none.
 */
import { CommandError, type Drone } from "../link/drone";
import { AckResult, FT, OP, Reason } from "../protocol/ids";
import { decodeAck } from "../protocol/messages";
import { Reader } from "../protocol/frame";
import { GuidedFlight, type End, type FlightState } from "../programs/guided";
import type { PcLink } from "./pcLink";

/** m and deg, or m/s and deg/s: forward, left, up, turn to the left */
export interface PcOrder { speed: boolean; fwd: number; left: number; up: number; turn: number }
export interface Entry { n: number; order: PcOrder | "land"; /** cut: the flight ended first */ state: "now" | "done" | "cut" | "refused"; reason: number }
export interface PcFlightState extends FlightState {
  /** the last orders, the newest at the end */
  log: Entry[];
  /** how many there were */
  n: number;
}

const LOG = 20;
/** the drone holds a speed for 0.5 s; then the order is over */
const SPEED_MS = 600;

/** the order in the bytes of MOVE or VELOCITY; null: wrong length */
export function decodeOrder(cmd: Uint8Array): PcOrder | null {
  const speed = cmd[0] === OP.VELOCITY, r = new Reader(cmd.subarray(speed ? 2 : 3));
  if (cmd.length !== (speed ? 10 : 13)) return null;
  return { speed, fwd: r.i16() / 100, left: r.i16() / 100, up: r.i16() / 100, turn: r.i16() / 10 };
}
const nothing = (o: PcOrder) => !o.fwd && !o.left && !o.up && !o.turn;

export class PcFlight extends GuidedFlight<PcFlightState> {
  readonly stopText = "pc.stop";
  /** MOVE under way to the drone: number of the order -> the number that the program gave to its last request */
  private asked = new Map<number, number>();
  /** VELOCITY: number of the app -> number of the program */
  private speeds = new Map<number, number>();
  private lastId = 0;
  private speedEnds: ReturnType<typeof setTimeout> | undefined;
  private unlisten: () => void;

  constructor(d: Drone, private pc: PcLink, radiusM: number) {
    super(d, radiusM, { phase: "starting", end: null, log: [], n: 0 });
    pc.onOrder = (cmd) => this.order(cmd);
    const offPc = pc.subscribe(() => { if (pc.getSnapshot().phase !== "on") this.lost(); });
    const offDrone = d.onFrame((type, p) => { if (type === FT.ACK) this.speedAnswer(p); });
    this.unlisten = () => { offPc(); offDrone(); };
  }

  async start() {
    if (this.pc.getSnapshot().phase !== "on") { this.finish("silent"); return; }
    await this.begin();
  }

  /** The page is closed: no order passes any more, and none gets an answer from here. */
  close() {
    this.stop();
    this.pc.onOrder = null;
  }

  protected finish(end: End) {
    if (this.over) return;
    clearTimeout(this.speedEnds);
    this.unlisten();
    this.endLast(end === "done" ? "done" : "cut");
    super.finish(end);
  }

  private lost() {
    const landing = this.s.phase === "landing";       // it goes on alone
    if (this.over || landing) return;
    this.finish("silent");
    this.hover();
  }

  private order(cmd: Uint8Array) {
    const [op, seq] = cmd, no = (reason: number, result: number = AckResult.REJECTED) => this.pc.answer(op, seq, result, reason);
    if (op !== OP.MOVE && op !== OP.VELOCITY && op !== OP.LAND && op !== OP.HOLD) { no(Reason.OTHER_LINK); return; }
    // asked again, because the answer was lost
    if ((op === OP.LAND && this.s.phase === "landing") || (op === OP.HOLD && this.s.end === "pc")) { no(Reason.NONE, AckResult.OK); return; }
    if (this.s.phase !== "running") { no(Reason.NONE); return; }
    if (op === OP.LAND) this.pcLands(seq);
    else if (op === OP.HOLD) this.pcEnds(seq);
    else {
      const o = decodeOrder(cmd);
      if (!o) no(Reason.NONE, AckResult.INVALID);
      else if (o.speed) this.speed(cmd, o);
      else this.move(cmd, o);
    }
  }

  private pcLands(seq: number) {
    this.add({ order: "land", state: "now" });
    this.set({ phase: "landing" });
    this.pass(OP.LAND, seq, this.d.land());
  }

  private pcEnds(seq: number) {
    this.finish("pc");
    this.pass(OP.HOLD, seq, this.d.hold());
  }

  private pass(op: number, seq: number, sent: Promise<unknown>) {
    sent.then(() => this.pc.answer(op, seq, AckResult.OK), (e: unknown) => {
      if (!(e instanceof CommandError)) throw e;
      if (typeof e.result === "number") this.pc.answer(op, seq, e.result, e.reason);        // no answer of the drone: the program asks again
    });
  }

  private move(cmd: Uint8Array, o: PcOrder) {
    const id = cmd[2], again = this.asked.has(id);
    this.asked.set(id, cmd[1]);
    if (id !== this.lastId) {
      this.lastId = id;
      if (!nothing(o)) this.add({ order: o, state: "now" });       // a program begins with an order that moves nothing
    }
    if (again) return;                                             // on its way: the answer goes to the newest request
    const answer = (result: number, reason: number) => this.pc.answer(OP.MOVE, this.asked.get(id)!, result, reason);
    this.d.send((seq) => { const b = cmd.slice(); b[1] = seq; return b; }).then(
      (a) => answer(a.result, a.reason),
      (e: unknown) => {
        if (!(e instanceof CommandError)) throw e;
        if (typeof e.result !== "number") return;
        answer(e.result, e.reason);
        if (e.reason) this.endMove(id, "refused", e.reason);
      },
    ).finally(() => this.asked.delete(id));
  }

  /** Sent once: a speed of half a second ago must not come back. */
  private speed(cmd: Uint8Array, o: PcOrder) {
    try {
      const mine = this.d.sendRaw((seq) => { const b = cmd.slice(); b[1] = seq; return b; });
      this.speeds.set(mine, cmd[1]);
    } catch (e) {
      if (!(e instanceof CommandError)) throw e;
      return;                                                      // no connection with the drone
    }
    if (this.speeds.size > 4) this.speeds.delete(this.speeds.keys().next().value!);
    const last = this.s.log.at(-1);
    if (last?.state === "now" && last.order !== "land" && last.order.speed) this.set({ log: [...this.s.log.slice(0, -1), { ...last, order: o }] });
    else if (!nothing(o)) this.add({ order: o, state: "now" });
    clearTimeout(this.speedEnds);
    this.speedEnds = setTimeout(() => this.endLast("done"), SPEED_MS);
  }

  private speedAnswer(p: Uint8Array) {
    const a = decodeAck(p), seq = this.speeds.get(a.seq);
    if (a.op !== OP.VELOCITY || seq === undefined) return;
    this.speeds.delete(a.seq);
    this.pc.answer(OP.VELOCITY, seq, a.result, a.reason);
    if (a.result === AckResult.REJECTED && a.reason) this.endLast("refused", a.reason);
  }

  private add(e: Omit<Entry, "n" | "reason">) {
    this.endLast("done");
    const n = this.s.n + 1;
    this.set({ n, log: [...this.s.log, { ...e, n, reason: 0 }].slice(-LOG) });
  }
  private endLast(state: Entry["state"], reason = 0) {
    const last = this.s.log.at(-1);
    if (last?.state === "now") this.set({ log: [...this.s.log.slice(0, -1), { ...last, state, reason }] });
  }
  private endMove(id: number, state: Entry["state"], reason = 0) { if (id === this.lastId) this.endLast(state, reason); }

  protected done(id: number) { this.endMove(id, "done"); }
}
