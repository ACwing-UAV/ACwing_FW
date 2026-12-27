/**
 * Sends a firmware to the drone over BLE or USB (ADR 0024). The drone takes the bytes in order and says how far it is
 * (FW frame): never beyond `next + room`, and back to `next` when it stops moving. The same file goes on from there after
 * an interruption. Port of `Updater` in `02 - Tools/01 - Python/acwing_tools/fwupdate.py`.
 */
import type { LogPort } from "../log/client";
import { AckResult, FT, FwPhase, OP } from "../protocol/ids";
import { FW_LEN, decodeAck, decodeFw, type FwMsg } from "../protocol/messages";
import type { FwImage } from "./image";

export interface FwPort extends LogPort {
  /** one FW_DATA command; resolves when it is written */
  block(bytes: Uint8Array): Promise<unknown>;
}

export type FwErrorKind =
  | "notFirmware" | "damaged" | "wrongBoard" | "tooLong"            // the file
  | "unsupported" | "refused" | "flash" | "image"                   // the drone says no
  | "offline" | "timeout"                                           // the link: worth another attempt
  | "cancelled" | "notStarted" | "wentBack" | "unconfirmed" | "noReturn";

export class FwError extends Error {
  constructor(readonly kind: FwErrorKind, readonly reason = 0) {
    super(reason ? `${kind}, reason ${reason}` : kind);
  }
  /** the link, not the file nor the drone */
  get passing() {
    return this.kind === "offline" || this.kind === "timeout";
  }
}

/** erase, send, check: `part` 0..1 */
export type FwStep = (step: "erase" | "send" | "check", part: number) => void;

const DRONE_ERROR: Record<number, FwErrorKind> = { 1: "flash", 2: "image", 3: "timeout" };
const wait = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));

export class FwClient {
  ackMs = 1000;
  tries = 3;
  /** `next` does not move for so long: blocks were lost, send again from there */
  stallMs = 500;
  /** no news at all: the link is gone */
  silenceMs = 6000;
  last: FwMsg | null = null;
  private lastAt = 0;

  constructor(readonly port: FwPort) {}

  /** One command and its ACK. The same command again after ackMs: none of them does harm when repeated. */
  private command(op: number, args = new Uint8Array(0)): Promise<void> {
    return new Promise((resolve, reject) => {
      const seqs = new Set<number>();
      let tries = 0;
      const end = (e?: FwError) => {
        clearInterval(timer);
        off();
        if (e) reject(e);
        else resolve();
      };
      const off = this.port.listen((type, p) => {
        if (type === FT.FW && p.length >= FW_LEN) this.take(p);
        if (type !== FT.ACK || p.length < 4) return;
        const a = decodeAck(p);
        if (a.op !== op || !seqs.has(a.seq)) return;
        if (a.result === AckResult.OK) end();
        else end(new FwError(a.result === AckResult.UNSUPPORTED ? "unsupported" : "refused", a.reason));
      });
      const fire = () => {
        if (tries++ >= this.tries) return end(new FwError("timeout"));
        try {
          seqs.add(this.port.send(op, args));
        } catch {
          end(new FwError("offline"));
        }
      };
      const timer = setInterval(fire, this.ackMs);
      fire();
    });
  }

  private take(p: Uint8Array) {
    this.last = decodeFw(p);
    this.lastAt = Date.now();
  }

  /** The state now. The FW frame comes before the ACK. */
  async info(): Promise<FwMsg> {
    this.last = null;
    await this.command(OP.FW_INFO);
    if (!this.last) throw new FwError("timeout");
    return this.last;
  }

  /** Until the drone has the whole image and its check is good. */
  async send(image: FwImage, onStep: FwStep = () => undefined, signal?: AbortSignal) {
    let m = await this.info();
    if (image.board !== m.board) throw new FwError("wrongBoard");
    if (image.data.length > m.max) throw new FwError("tooLong");
    const busy = m.phase === FwPhase.ERASING || m.phase === FwPhase.RECEIVING || m.phase === FwPhase.CHECKING;
    if (busy && m.id !== image.id) {
      await this.command(OP.FW_ABORT);
      for (let i = 0; i < 50 && m.phase !== FwPhase.IDLE; ++i) {     // the sector being erased comes to its end
        await wait(100);
        m = await this.info();
      }
    }
    const off = this.port.listen((type, p) => { if (type === FT.FW && p.length >= FW_LEN) this.take(p); });
    this.port.begin?.();
    try {
      await this.command(OP.FW_BEGIN, beginArgs(image));
      await this.info();
      await this.blocks(image, onStep, signal);
    } finally {
      this.port.end?.();
      off();
    }
  }

  private async blocks(image: FwImage, onStep: FwStep, signal?: AbortSignal) {
    const size = image.data.length;
    let at = this.last!.next, seen = at, movedAt = Date.now(), backAt = movedAt;
    for (;;) {
      const m = this.last!, now = Date.now();
      if (signal?.aborted) {
        await this.command(OP.FW_ABORT).catch(() => undefined);
        throw new FwError("cancelled");
      }
      if (m.phase === FwPhase.READY) return;
      if (m.phase === FwPhase.FAILED) throw new FwError(DRONE_ERROR[m.error] ?? "image");
      if (m.phase === FwPhase.IDLE || m.id !== image.id) throw new FwError("timeout");   // it restarted, or another app
      if (now - this.lastAt > this.silenceMs) throw new FwError("timeout");
      if (m.phase === FwPhase.ERASING) onStep("erase", m.progress / 100);
      if (m.phase === FwPhase.CHECKING) onStep("check", 1);
      if (m.phase !== FwPhase.RECEIVING) { await wait(20); continue; }

      onStep("send", m.next / size);
      if (m.next !== seen) { seen = m.next; movedAt = now; }
      const stalled = now - movedAt > this.stallMs && now - backAt > this.stallMs;
      if (at < m.next || stalled) { at = m.next; backAt = now; }
      const end = Math.min(size, m.next + m.room);
      if (at >= end) { await wait(5); continue; }
      const n = Math.min(m.chunk, end - at);
      await this.port.block(blockCommand(at, image.data.subarray(at, at + n))).catch(() => { throw new FwError("offline"); });
      at += n;
    }
  }

  /** Restart with the new firmware. The answer may be lost with the link, and a repetition is refused: that is fine. */
  async apply() {
    await this.command(OP.FW_APPLY).catch((e: FwError) => {
      if (!e.passing && this.last?.phase !== FwPhase.RESTARTING) throw e;
    });
  }
}

export function beginArgs(image: FwImage) {
  const a = new Uint8Array(12);
  new DataView(a.buffer).setUint32(0, image.data.length, true);
  for (let i = 0; i < 8; ++i) a[4 + i] = parseInt(image.id.slice(2 * i, 2 * i + 2), 16);
  return a;
}

export function blockCommand(offset: number, data: Uint8Array) {
  const b = new Uint8Array(6 + data.length);
  b[0] = OP.FW_DATA;
  new DataView(b.buffer).setUint32(2, offset, true);
  b.set(data, 6);
  return b;
}
