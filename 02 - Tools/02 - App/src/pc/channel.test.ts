import { expect, it } from "vitest";
import { byHand, Channel, fromQr, Kind } from "./channel";

const hex = (b: Uint8Array) => Buffer.from(b).toString("hex"), text = (s: string) => new TextEncoder().encode(s);
const CODE = "ABCDEFGHIJKLMNOP";
/** the first record of a PC with a nonce of zeros to a phone with 0..15: tests/test_phone.py has the same one */
const VECTOR = "0700004c41422d3037de77c33b226169f21f3be53dc247a56d";
const opening = Uint8Array.from([...text("ACWING1\n"), ...new Uint8Array(16)]);
const mine = () => new Channel(CODE, Uint8Array.from({ length: 16 }, (_, i) => i));

it("reads what the PC signs, whole or in pieces", () => {
  const c = mine(), v = Uint8Array.from(Buffer.from(VECTOR, "hex"));
  expect(c.open(opening.slice(0, 5))).toEqual([]);
  expect(c.ready).toBe(false);
  expect(c.open(opening.slice(5))).toEqual([]);
  expect(c.open(v.slice(0, 9))).toEqual([]);
  expect(c.open(v.slice(9))).toEqual([{ kind: Kind.HELLO, body: text("LAB-07") }]);
});

it("refuses a changed record, a repeated one, another code, another program", () => {
  const v = Uint8Array.from(Buffer.from(VECTOR, "hex"));
  const after = (c: Channel, b: Uint8Array) => { c.open(opening); return c.open(b); };
  const changed = v.slice(); changed[4] ^= 1;
  expect(after(mine(), changed)).toBeNull();
  const twice = mine();
  expect(after(twice, v)).toHaveLength(1);
  expect(twice.open(v)).toBeNull();
  expect(after(new Channel("ABCDEFGHIJKLMNOQ", Uint8Array.from({ length: 16 }, (_, i) => i)), v)).toBeNull();
  expect(mine().open(text("HTTP/1.1 200 OK"))).toBeNull();
  expect(hex(mine().opening)).toBe(hex(text("ACWING1\n")) + "000102030405060708090a0b0c0d0e0f");
});

it("the address and the code, from the screen or by hand", () => {
  const pc = { host: "192.168.1.7", port: 5771, code: CODE };
  expect(fromQr(`ACWING:192.168.1.7:5771:${CODE}`)).toEqual(pc);
  expect(byHand(" 192.168.1.7 ", "abcd efgh ijkl mnop")).toEqual(pc);
  expect(byHand("lab-07.local:6000", CODE)).toEqual({ host: "lab-07.local", port: 6000, code: CODE });
  expect(byHand("1.2.3.4", "0BCD1FGH8JKLMNOP")?.code).toBe("OBCDIFGHBJKLMNOP");      // letters read as numbers
  for (const [a, c] of [["", CODE], ["1.2.3.4:99999", CODE], ["1.2.3.4", "ABCD"], ["1.2.3.4/x", CODE]]) expect(byHand(a, c)).toBeNull();
  for (const q of ["https://example.com", `ACWING:1.2.3.4:5771:${CODE}X`, ""]) expect(fromQr(q)).toBeNull();
});
