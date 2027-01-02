/** For the tests: a PC on the other side of the connection, as acwing_tools/phone.py, with the crypto of Node. */
import { createHmac } from "node:crypto";
import { Cmd } from "../protocol/commands";
import { encodeFrame, StreamParser } from "../protocol/frame";
import { FT } from "../protocol/ids";
import { Kind } from "./channel";
import type { SocketEvents } from "./socket";

export const CODE = "ABCDEFGHIJKLMNOP";
const KEY = Buffer.from("00443214c74254b635cf", "hex");

/** it answers the pings and keeps what it gets */
export class FakePc {
  on!: SocketEvents;
  mute = false;
  acks: number[][] = [];
  frames = new Set<number>();
  private keys: Buffer[] = [];
  private sent = 0;
  private rest = Buffer.alloc(0);
  private parser = new StreamParser();
  open = async (_h: string, _p: number, on: SocketEvents) => {
    this.on = on;
    this.keys = []; this.sent = 0; this.rest = Buffer.alloc(0);
    this.arrives(Buffer.concat([Buffer.from("ACWING1\n"), Buffer.alloc(16)]));
    return { write: (b: Uint8Array) => this.read(Buffer.from(b)), close: () => undefined };
  };
  private arrives(b: Uint8Array) { setTimeout(() => this.on.data(b), 1); }
  say(kind: number, body: Uint8Array) {
    if (this.mute) return;
    const head = Buffer.concat([Buffer.from([(body.length + 1) & 255, (body.length + 1) >> 8, kind]), body]), n = Buffer.alloc(4);
    n.writeUInt32LE(this.sent++);
    this.arrives(Buffer.concat([head, createHmac("sha256", this.keys[0]).update(n).update(head).digest().subarray(0, 16)]));
  }
  order(...bytes: number[]) { this.say(Kind.FRAMES, encodeFrame(FT.CMD, Uint8Array.from(bytes))); }
  move(seq: number, id: number, fwd: number) { this.order(...Cmd.move(seq, id, { fwd, left: 0, up: 0, turn: 0, v: 0.5 })); }
  private read(b: Buffer) {
    this.rest = Buffer.concat([this.rest, b]);
    if (!this.keys.length) {
      if (this.rest.length < 24) return;
      const both = Buffer.concat([Buffer.alloc(16), this.rest.subarray(8, 24)]);
      this.keys = ["pc", "phone"].map((w) => createHmac("sha256", KEY).update(w).update(both).digest());
      this.rest = this.rest.subarray(24);
      this.say(Kind.HELLO, new TextEncoder().encode("LAB-07"));
    }
    while (this.rest.length > 2 && this.rest.length >= 18 + this.rest.readUInt16LE(0)) {
      const n = this.rest.readUInt16LE(0), kind = this.rest[2], body = this.rest.subarray(3, 2 + n);
      this.rest = this.rest.subarray(18 + n);
      if (kind === Kind.PING) this.say(Kind.PONG, body);
      if (kind === Kind.FRAMES) for (const f of this.parser.push(body)) { this.frames.add(f.type); if (f.type === FT.ACK) this.acks.push([...f.payload]); }
    }
  }
}
