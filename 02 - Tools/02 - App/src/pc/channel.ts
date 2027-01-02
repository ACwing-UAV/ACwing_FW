/**
 * The conversation with a PC (ADR 0035): records on a TCP connection, each one signed with the code that the PC shows. The
 * format and the reasons: acwing_tools/phone_link.py, the other side. Pure module.
 */
import { hmac } from "@noble/hashes/hmac.js";
import { sha256 } from "@noble/hashes/sha2.js";

const MAGIC = new TextEncoder().encode("ACWING1\n");
const OPENING = MAGIC.length + 16, TAG = 16, LONGEST = 4096;
export const Kind = { HELLO: 0, FRAMES: 1, PING: 2, PONG: 3, PROGRAMS: 4 } as const;

export interface Invitation { host: string; port: number; code: string }
const PORT = 5771;
const LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567";

/** what the pilot wrote: "192.168.1.7" or "192.168.1.7:5771", and the code with or without spaces. null: not valid */
export function byHand(address: string, code: string): Invitation | null {
  const a = /^([\w.-]+?)(?::(\d{1,5}))?$/.exec(address.trim()), port = Number(a?.[2] ?? PORT);
  const c = code.toUpperCase().replace(/[\s-]/g, "").replace(/0/g, "O").replace(/1/g, "I").replace(/8/g, "B");
  return a && port > 0 && port < 65536 && /^[A-Z2-7]{16}$/.test(c) ? { host: a[1], port, code: c } : null;
}

/** the text of the QR code */
export function fromQr(text: string): Invitation | null {
  const m = /^ACWING:([^:]+):(\d+):([A-Z2-7]{16})$/.exec(text);
  return m && byHand(`${m[1]}:${m[2]}`, m[3]);
}

function secret(code: string) {
  const out = new Uint8Array(10);
  let bits = 0, n = 0, i = 0;
  for (const c of code) {
    bits = (bits << 5) | LETTERS.indexOf(c);
    n += 5;
    if (n >= 8) { n -= 8; out[i++] = (bits >> n) & 255; bits &= (1 << n) - 1; }
  }
  return out;
}

const join = (...parts: Uint8Array[]) => {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let at = 0;
  for (const p of parts) { out.set(p, at); at += p.length; }
  return out;
};
const number = (n: number) => Uint8Array.of(n & 255, (n >> 8) & 255, (n >> 16) & 255, n >>> 24);
/** every byte is compared, so that the time says nothing about the first wrong one */
const same = (a: Uint8Array, b: Uint8Array) => a.length === b.length && a.reduce((d, x, i) => d | (x ^ b[i]), 0) === 0;

export class Channel {
  readonly opening: Uint8Array;
  private nonce: Uint8Array;
  private out: Uint8Array | null = null;
  private in: Uint8Array | null = null;
  private sent = 0;
  private seen = 0;
  private rest = new Uint8Array(0);

  constructor(private code: string, nonce?: Uint8Array) {
    this.nonce = nonce ?? crypto.getRandomValues(new Uint8Array(16));
    this.opening = join(MAGIC, this.nonce);
  }

  get ready() { return this.out !== null; }

  seal(kind: number, body: Uint8Array = new Uint8Array(0)): Uint8Array {
    const n = body.length + 1, head = join(Uint8Array.of(n & 255, n >> 8, kind), body);
    return join(head, hmac(sha256, this.out!, join(number(this.sent++), head)).subarray(0, TAG));
  }

  /** The whole records up to now. null: not our PC, or not its code; the connection has to be closed. */
  open(data: Uint8Array): { kind: number; body: Uint8Array }[] | null {
    this.rest = join(this.rest, data);
    const got: { kind: number; body: Uint8Array }[] = [];
    if (!this.ready) {
      if (!same(this.rest.subarray(0, MAGIC.length), MAGIC.subarray(0, this.rest.length))) return null;
      if (this.rest.length < OPENING) return got;
      const both = join(this.rest.subarray(MAGIC.length, OPENING), this.nonce), key = secret(this.code), text = new TextEncoder();
      this.in = hmac(sha256, key, join(text.encode("pc"), both));
      this.out = hmac(sha256, key, join(text.encode("phone"), both));
      this.rest = this.rest.slice(OPENING);
    }
    while (this.rest.length >= 2) {
      const n = this.rest[0] | (this.rest[1] << 8);
      if (n < 1 || n > LONGEST) return null;
      if (this.rest.length < 2 + n + TAG) break;
      const head = this.rest.subarray(0, 2 + n);
      if (!same(this.rest.subarray(2 + n, 2 + n + TAG), hmac(sha256, this.in!, join(number(this.seen++), head)).subarray(0, TAG))) return null;
      got.push({ kind: head[2], body: head.slice(3) });
      this.rest = this.rest.slice(2 + n + TAG);
    }
    return got;
  }
}
