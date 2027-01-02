/**
 * The connection with the PC: who it is, whether it answers, its orders, and the frames of the drone for it. It decides
 * nothing: what an order may do is in pcFlight.ts.
 */
import type { Drone } from "../link/drone";
import { encodeFrame, StreamParser } from "../protocol/frame";
import { AckResult, FT, Reason } from "../protocol/ids";
import { Channel, Kind, type Invitation } from "./channel";
import type { OpenSocket, PcSocket } from "./socket";

const PING_MS = 500;
/** without an answer for so long, the PC is gone */
export const SILENT_MS = 3000;
/** long enough for the question of the phone about the local network, the first time */
const OPEN_MS = 15_000;
/** what a program may read: the state of the drone. Not the answers to the app, the settings, the flight log */
const SHOWN: ReadonlySet<number> = new Set([FT.STATE, FT.STATUS, FT.CAPS, FT.FLIGHT, FT.POWER, FT.NAV, FT.MOTORS, FT.SYSTEM, FT.EVENT]);

/** nobody: no answer at that address. code: not the code of that PC. silent: it was connected */
export type PcTrouble = "nobody" | "code" | "silent";
export interface PcState {
  phase: "off" | "opening" | "on";
  name: string;
  /** there and back, ms */
  ms: number | null;
  /** programs that are running on the PC */
  programs: number;
  trouble: PcTrouble | null;
}
const OFF: PcState = { phase: "off", name: "", ms: null, programs: 0, trouble: null };

export class PcLink {
  private s = OFF;
  private listeners = new Set<() => void>();
  private socket: PcSocket | null = null;
  private channel: Channel | null = null;
  private timer: ReturnType<typeof setInterval> | undefined;
  private off: (() => void) | null = null;
  private heard = 0;
  private attempt = 0;
  private frames = new StreamParser();
  /** the PC that was connected last, for "connect again" */
  invitation: Invitation | null = null;
  /** an order of a program: op, seq, arguments */
  onOrder: ((cmd: Uint8Array) => void) | null = null;

  constructor(private d: Drone, private open: OpenSocket) {}

  subscribe = (fn: () => void) => { this.listeners.add(fn); return () => { this.listeners.delete(fn); }; };
  getSnapshot = () => this.s;
  private set(p: Partial<PcState>) { this.s = { ...this.s, ...p }; this.listeners.forEach((l) => l()); }

  async connect(to: Invitation) {
    this.leave(null);
    const n = ++this.attempt;
    this.invitation = to;
    this.set({ ...OFF, phase: "opening" });
    setTimeout(() => { if (n === this.attempt && this.s.phase === "opening") this.leave("nobody"); }, OPEN_MS);
    const channel = new Channel(to.code), before: Uint8Array[] = [];
    try {
      const socket = await this.open(to.host, to.port, {
        data: (b) => { if (n !== this.attempt) return; if (this.socket) this.read(b); else before.push(b); },
        // closed before it says its name: it did not like our code
        closed: () => { if (n === this.attempt) this.leave(this.s.phase === "on" ? "silent" : "code"); },
      });
      if (n !== this.attempt) { socket.close(); return; }
      this.socket = socket;
      this.channel = channel;
      this.frames.reset();
      socket.write(channel.opening);
      before.forEach((b) => this.read(b));
    } catch {
      if (n === this.attempt) this.leave("nobody");
    }
  }

  disconnect() { this.leave(null); }

  private leave(trouble: PcTrouble | null) {
    this.attempt++;
    clearInterval(this.timer);
    this.off?.();
    this.off = null;
    this.socket?.close();
    this.socket = null;
    this.channel = null;
    this.set({ phase: "off", ms: null, programs: 0, trouble });
  }

  private write(kind: number, body?: Uint8Array) { this.socket?.write(this.channel!.seal(kind, body)); }

  private read(b: Uint8Array) {
    const c = this.channel!, was = c.ready, got = c.open(b);
    if (!got) { this.leave("code"); return; }
    if (!was && c.ready) this.write(Kind.HELLO, new TextEncoder().encode("ACwing Pilot"));
    for (const { kind, body } of got) {
      this.heard = Date.now();
      if (kind === Kind.HELLO && this.s.phase === "opening") this.welcome(new TextDecoder().decode(body));
      else if (kind === Kind.PONG && body.length === 4) this.set({ ms: ((Date.now() >>> 0) - new DataView(body.buffer, body.byteOffset).getUint32(0, true)) >>> 0 });
      else if (kind === Kind.PROGRAMS && body.length) this.set({ programs: body[0] });
      else if (kind === Kind.FRAMES) {
        for (const f of this.frames.push(body)) if (f.type === FT.CMD && f.payload.length >= 2) this.order(f.payload);
      }
      if (!this.socket) return;
    }
  }

  private welcome(name: string) {
    this.set({ phase: "on", name, trouble: null });
    this.off = this.d.onFrame((type, p) => { if (SHOWN.has(type)) this.write(Kind.FRAMES, encodeFrame(type, p)); });
    const ping = () => {
      if (Date.now() - this.heard > SILENT_MS) { this.leave("silent"); return; }
      const t = new Uint8Array(4);
      new DataView(t.buffer).setUint32(0, Date.now() >>> 0, true);
      this.write(Kind.PING, t);
    };
    this.timer = setInterval(ping, PING_MS);
    ping();
  }

  private order(cmd: Uint8Array) {
    if (this.onOrder) this.onOrder(cmd);
    else this.answer(cmd[0], cmd[1], AckResult.REJECTED);
  }

  /** The answer to an order, with the number that the program gave it. */
  answer(op: number, seq: number, result: number, reason: number = Reason.NONE) {
    this.write(Kind.FRAMES, encodeFrame(FT.ACK, Uint8Array.of(op, seq, result, reason)));
  }
}
