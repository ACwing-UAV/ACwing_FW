/**
 * The firmware update of the simulated drone, with the rules of `04 - FC_H7_FW/app/fw_update.c`: bytes in order, room of
 * 6 KB, check at the end, restart, trial. The signature is not checked: a file is good if it has the format, the board
 * and the hash that was announced.
 */
import { parseImage, type FwImage } from "../fwupdate/image";
import { AckResult, FwPhase, OP, Reason } from "../protocol/ids";
import type { FwMsg } from "../protocol/messages";
import type { Reader } from "../protocol/frame";
import { hex } from "../protocol/messages";

type Link = "ble" | "usb";
const ROOM = 6144;
const MAX = 0xa0000;
/** h7-fc_b */
export const SIM_BOARD = "aa4e9394";

export const isFwOp = (op: number) => op >= OP.FW_INFO && op <= OP.FW_ABORT;

/** what still passes during an update */
const FREE = new Set<number>([OP.KILL, OP.DISARM, OP.CAL_ABORT, OP.PARAM_GET, OP.PARAM_LIST, OP.REQUEST, OP.STREAM_RATES, OP.SET_TIME]);

export class SimFirmware {
  /** seconds; the tests make them shorter */
  offS = 6;
  trialS = 8;
  /** tests: share of the blocks that gets lost; the check fails; the new firmware does not start, or goes back */
  loss = 0;
  badCheck = false;
  outcome: "good" | "notStarted" | "wentBack" = "good";
  /** the drone is restarting: silence */
  off = false;

  private phase: FwPhase = FwPhase.IDLE;
  private error = 0;
  private confirmed = true;
  private run = "00112233445566aa";
  private id = "0000000000000000";
  private data = new Uint8Array(0);
  private next = 0;
  private link: Link = "ble";
  private at = 0;       // time of the last change of phase
  private told = 0;
  private image: FwImage | null = null;

  constructor(private tell: (link: Link, m: FwMsg) => void) {}

  get busy() {
    return this.phase === FwPhase.ERASING || this.phase === FwPhase.RECEIVING || this.phase === FwPhase.CHECKING || this.phase === FwPhase.RESTARTING;
  }
  blocks = (op: number) => this.busy && !FREE.has(op);

  private msg(link: Link): FwMsg {
    const receiving = this.phase === FwPhase.RECEIVING;
    return {
      phase: this.phase, error: this.error, confirmed: this.confirmed, progress: 100, chunk: link === "usb" ? 240 : 238,
      room: receiving ? Math.min(ROOM, this.data.length - this.next) : 0, next: this.next, size: this.data.length, max: MAX,
      board: SIM_BOARD, id: this.id, run: this.run,
    };
  }

  private enter(phase: FwPhase, t: number, error = 0) {
    this.phase = phase;
    this.error = error;
    this.at = t;
    this.tell(this.link, this.msg(this.link));
  }

  command(link: Link, op: number, r: Reader, armed: boolean, t: number): [number, number] {
    const res = this.execute(link, op, r, armed, t);
    this.tell(link, this.msg(link));
    return res;
  }

  private execute(link: Link, op: number, r: Reader, armed: boolean, t: number): [number, number] {
    const ok: [number, number] = [AckResult.OK, Reason.NONE];
    if (op === OP.FW_ABORT) {
      if (this.phase === FwPhase.RESTARTING) return [AckResult.REJECTED, Reason.NONE];
      this.phase = FwPhase.IDLE;
      return ok;
    }
    if (op === OP.FW_APPLY) {
      if (this.phase !== FwPhase.READY) return [AckResult.REJECTED, Reason.NONE];
      if (armed) return [AckResult.REJECTED, Reason.ARMED];
      this.link = link;
      this.enter(FwPhase.RESTARTING, t);
      return ok;
    }
    if (op !== OP.FW_BEGIN) return ok;
    const size = r.u32(), id = hex(r.bytes(8));
    const same = id === this.id && size === this.data.length;
    if (this.phase === FwPhase.READY && same) return ok;
    if (this.busy) return link !== this.link ? [AckResult.REJECTED, Reason.OTHER_LINK] : same ? ok : [AckResult.BUSY, Reason.NONE];
    if (size <= 1024 || size > MAX) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
    if (!this.confirmed) return [AckResult.REJECTED, Reason.FW_UNCONFIRMED];
    if (armed) return [AckResult.REJECTED, Reason.ARMED];
    this.link = link;
    this.id = id;
    this.data = new Uint8Array(size);
    this.next = 0;
    this.enter(FwPhase.ERASING, t);
    return ok;
  }

  block(link: Link, b: Uint8Array) {
    if (this.phase !== FwPhase.RECEIVING || link !== this.link || Math.random() < this.loss) return;
    const at = new DataView(b.buffer, b.byteOffset).getUint32(2, true), d = b.subarray(6);
    if (at !== this.next || at + d.length > this.data.length) return;
    this.data.set(d, at);
    this.next += d.length;
  }

  /** At every step of the simulation. The version, when a new firmware has just started. */
  step(t: number): [number, number, number] | null {
    const since = t - this.at;
    if (this.phase === FwPhase.ERASING && since > 1) this.enter(FwPhase.RECEIVING, t);
    else if (this.phase === FwPhase.RECEIVING && this.next === this.data.length) this.enter(FwPhase.CHECKING, t);
    else if (this.phase === FwPhase.CHECKING && since > 0.3) this.check(t);
    else if (this.phase === FwPhase.RESTARTING && since > 0.5) {
      this.off = since < 0.5 + this.offS;
      if (!this.off) return this.start(t);
    }
    if (!this.confirmed && since > this.trialS) {
      if (this.outcome === "wentBack") this.run = "00112233445566aa";
      this.confirmed = true;
    }
    if (this.busy && !this.off && t - this.told >= 0.04) {
      this.told = t;
      this.tell(this.link, this.msg(this.link));
    }
    return null;
  }

  private check(t: number) {
    this.image = null;
    try {
      this.image = parseImage(this.data);
    } catch { /* refused below */ }
    const good = !!this.image && this.image.board === SIM_BOARD && this.image.id === this.id && !this.badCheck;
    this.enter(good ? FwPhase.READY : FwPhase.FAILED, t, good ? 0 : 2);
  }

  private start(t: number): [number, number, number] | null {
    this.phase = FwPhase.IDLE;
    this.at = t;
    if (this.outcome === "notStarted" || !this.image) return null;
    this.run = this.image.id;
    this.confirmed = false;
    return this.image.version.split(".").map(Number) as [number, number, number];
  }
}

/** A file with the right format, for the simulator and the tests: random bytes, a hash that nobody checks. */
export function demoImage(version = [0, 99, 0], bytes = 60_000, board = SIM_BOARD): Uint8Array {
  const u = (n: number, v: number) => Array.from({ length: n }, (_, i) => (v >>> (8 * i)) & 0xff);
  const head = [...u(4, 0x96f3b83d), ...u(4, 0), ...u(2, 1024), ...u(2, 24), ...u(4, bytes), ...u(4, 0), version[0], version[1], ...u(2, version[2])];
  const id = board.match(/../g)!.map((x) => parseInt(x, 16));
  const tail = [...u(2, 0x6908), ...u(2, 24), ...u(2, 0x75), ...u(2, 16), ...id, ...new Array(12).fill(7)];
  const hash = Array.from({ length: 32 }, () => Math.floor(Math.random() * 256));
  const end = [...u(2, 0x6907), ...u(2, 40), ...u(2, 0x10), ...u(2, 32), ...hash];
  const out = new Uint8Array(1024 + bytes + tail.length + end.length);
  out.set(head);
  for (let i = 1024; i < 1024 + bytes; ++i) out[i] = (i * 31) & 0xff;
  out.set(tail, 1024 + bytes);
  out.set(end, 1024 + bytes + tail.length);
  return out;
}
