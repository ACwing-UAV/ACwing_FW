/**
 * The one way out to the drone (HANDOVER_INDOOR.md, A5): one write in flight, and the next one is always the most
 * urgent. Without it every write joined the first-in first-out queue of the Bluetooth plugin, and a KILL waited behind
 * RC frames, parameter writes and log requests.
 *
 * Order: KILL, then LAND / DISARM, then the other commands (first in, first out), then the newest RC / HEARTBEAT.
 * Last of all the blocks of a firmware update (writeBlock): they never delay anything.
 * A waiting RC, HEARTBEAT or KILL is replaced by the next one, a command by its own repetition: nothing piles up.
 *
 * A write that has not returned after STUCK_MS is given up and the next one goes out. The transport gets the same
 * time limit, because the plugin has a queue of its own: a write stuck there would hold everything behind it.
 *
 * Pure module: no DOM, no link; it writes through the function it is given.
 */
import { OP } from "../protocol/ids";

/** a write takes one or two connection intervals (≤ 50 ms each); after this long it is not coming back */
export const STUCK_MS = 200;

export type WriteFn = (bytes: Uint8Array, timeoutMs: number) => Promise<void>;

const enum Rank { KILL, STOP, COMMAND, STREAM, BLOCK }

const rankOf = (op: number): Rank =>
  op === OP.KILL ? Rank.KILL
    : op === OP.LAND || op === OP.DISARM ? Rank.STOP
    : op === OP.RC || op === OP.HEARTBEAT ? Rank.STREAM
    : op === OP.FW_DATA ? Rank.BLOCK
    : Rank.COMMAND;

/** two waiting frames with the same key are the same order: the newer one takes the place of the older */
const keyOf = (b: Uint8Array): string => {
  const rank = rankOf(b[0]);
  if (rank === Rank.KILL || rank === Rank.STREAM || rank === Rank.BLOCK) return `rank ${rank}`;
  return b[0] < OP.HEARTBEAT ? `legacy ${b[0]}` : `${b[0]}:${b[1]}`;
};

export class WriteLane {
  private waiting = new Map<string, Uint8Array>();
  private inFlight: object | null = null;
  private timer: ReturnType<typeof setTimeout> | undefined;
  private closed = false;
  private blockDone: (() => void) | null = null;

  constructor(private write: WriteFn) {}

  push(bytes: Uint8Array) {
    if (this.closed) return;
    this.waiting.set(keyOf(bytes), bytes);      // an existing key keeps its place in the order
    this.next();
  }

  /** A block of a firmware update, one at a time: resolves when it is written (or given up, or the link is closed). */
  writeBlock(bytes: Uint8Array): Promise<void> {
    return new Promise((resolve) => {
      if (this.closed) return resolve();
      this.blockDone = resolve;
      this.push(bytes);
    });
  }

  /** Takes back the frames with these opcodes that are still waiting here. */
  withdraw(ops: ReadonlySet<number>) {
    for (const [key, b] of this.waiting) if (ops.has(b[0])) this.waiting.delete(key);
  }

  /** The link is gone: what waits here belongs to it, and is not sent on the next one. */
  close() {
    this.closed = true;
    this.waiting.clear();
    clearTimeout(this.timer);
    this.endBlock();
  }

  private next() {
    if (this.inFlight || this.closed) return;
    const key = this.mostUrgent();
    if (key === null) return;
    const bytes = this.waiting.get(key)!;
    this.waiting.delete(key);
    this.start(bytes);
  }

  private endBlock() {
    const done = this.blockDone;
    this.blockDone = null;
    done?.();
  }

  private mostUrgent(): string | null {
    let best: string | null = null;
    let rank = Infinity;
    for (const [key, b] of this.waiting) {
      if (rankOf(b[0]) < rank) { rank = rankOf(b[0]); best = key; }
    }
    return best;
  }

  private start(bytes: Uint8Array) {
    const token = (this.inFlight = {});
    const done = () => {
      if (this.inFlight !== token) return;      // given up before: a later write is in flight now
      clearTimeout(this.timer);
      this.inFlight = null;
      if (bytes[0] === OP.FW_DATA) this.endBlock();
      this.next();
    };
    this.timer = setTimeout(done, STUCK_MS);
    this.write(bytes, STUCK_MS).then(done, done);   // failed: the sender repeats (commands, KILL) or sends a newer one (RC)
  }
}
