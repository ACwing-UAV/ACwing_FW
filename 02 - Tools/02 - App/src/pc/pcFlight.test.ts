/** The orders of a PC on the simulated drone, over the real protocol. The PC is made here, with the real channel. */
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Drone } from "../link/drone";
import { neutral } from "../link/rcGate";
import { AckResult, AutoAction, FF, FT, OP, Reason } from "../protocol/ids";
import { SimTransport } from "../sim/simTransport";
import { CODE, FakePc } from "./fakePc";
import { PcFlight } from "./pcFlight";
import { PcLink, SILENT_MS } from "./pcLink";

let d: Drone, link: SimTransport, pc: FakePc, pcLink: PcLink;
const run = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const flight = () => d.getSnapshot().flight!;
const at = () => { const s = link.drone as unknown as { posN: number; posE: number }; return { n: s.posN, e: s.posE }; };
const moved = (a: { n: number; e: number }) => Math.hypot(at().n - a.n, at().e - a.e);

beforeEach(async () => {
  vi.useFakeTimers();
  d = new Drone(null);
  link = new SimTransport("indoor");
  await d.connect(link);
  d.setRc(neutral(0));
  await run(3000);
  const armed = d.arm();
  await run(200);
  await armed;
  const t = d.takeoff(1);
  await run(4000);
  await t;
  pc = new FakePc();
  pcLink = new PcLink(d, pc.open);
  const c = pcLink.connect({ host: "pc", port: 1, code: CODE });
  await run(200);
  await c;
  expect(pcLink.getSnapshot()).toMatchObject({ phase: "on", name: "LAB-07", trouble: null });
}, 20_000);
afterEach(async () => { pcLink.disconnect(); await d.disconnect(); vi.useRealTimers(); });
async function allow(radius = 2) { const f = new PcFlight(d, pcLink, radius); void f.start(); await run(400); return f; }

it("before the permission the PC reads the drone and cannot move it", async () => {
  const a = at();
  pc.move(5, 1, 1);
  await run(1000);
  expect(pc.acks).toEqual([[OP.MOVE, 5, AckResult.REJECTED, Reason.NONE]]);
  expect(moved(a)).toBeLessThan(0.05);
  expect([...pc.frames].sort((x, y) => x - y)).toEqual(expect.arrayContaining([FT.FLIGHT, FT.POWER, FT.NAV]));
  expect(pc.frames.has(FT.PARAM)).toBe(false);
});

it("with it, an order flies, and the log follows it", async () => {
  const f = await allow(), a = at();
  pc.move(6, 9, 1);
  await run(300);
  expect(pc.acks).toEqual([[OP.MOVE, 6, AckResult.OK, 0]]);
  expect(f.getSnapshot().log).toMatchObject([{ order: { fwd: 1, speed: false }, state: "now" }]);
  await run(6000);
  expect(moved(a)).toBeCloseTo(1, 1);
  expect(f.getSnapshot()).toMatchObject({ phase: "running", n: 1, log: [{ state: "done" }] });
  pc.move(7, 10, 5);                                   // out of the circle: refused, and the program may go on
  await run(300);
  expect(pc.acks.at(-1)).toEqual([OP.MOVE, 7, AckResult.REJECTED, Reason.OUT_OF_RANGE]);
  expect(f.getSnapshot()).toMatchObject({ phase: "running", log: [{ state: "done" }, { state: "refused", reason: Reason.OUT_OF_RANGE }] });
});

it("nothing but the orders of a program passes, also with the permission", async () => {
  await allow();
  for (const op of [OP.ARM, OP.DISARM, OP.KILL, OP.TAKEOFF, OP.RC, OP.SET_MODE, OP.PARAM_SET, OP.GUIDED]) pc.order(op, 3, 0, 0, 0, 0);
  pc.order(OP.MOVE, 4, 1);                             // too short
  await run(500);
  expect(pc.acks.slice(0, 8).every(([, seq, r, why]) => seq === 3 && r === AckResult.REJECTED && why === Reason.OTHER_LINK)).toBe(true);
  expect(pc.acks[8]).toEqual([OP.MOVE, 4, AckResult.INVALID, 0]);
  expect(flight().auto).toBe(AutoAction.GUIDED);
});

it("a PC that says nothing: hover after 3 s, and no permission when it comes back", async () => {
  const f = await allow();
  pc.mute = true;
  await run(SILENT_MS - 600);
  expect(f.getSnapshot().phase).toBe("running");
  await run(1700);
  expect(f.getSnapshot()).toMatchObject({ phase: "ended", end: "silent" });
  expect(pcLink.getSnapshot()).toMatchObject({ phase: "off", trouble: "silent", name: "LAB-07" });
  expect(flight().auto).toBe(AutoAction.HOLD);
  pc.mute = false;
  pc.acks = [];
  void pcLink.connect(pcLink.invitation!);
  await run(200);
  pc.move(8, 20, 1);
  await run(500);
  expect(pc.acks).toEqual([[OP.MOVE, 8, AckResult.REJECTED, 0]]);
  expect(flight().auto).toBe(AutoAction.HOLD);
});

it("a speed moves it until the PC stops asking, and is one line of the log", async () => {
  const f = await allow(), a = at();
  for (let i = 0; i < 8; i++) { pc.order(OP.VELOCITY, 30 + i, 50, 0, 0, 0, 0, 0, 0, 0); await run(200); }      // 0.5 m/s forward
  expect(pc.acks).toHaveLength(8);
  expect(pc.acks[7]).toEqual([OP.VELOCITY, 37, AckResult.OK, 0]);
  expect(f.getSnapshot()).toMatchObject({ n: 1, log: [{ order: { speed: true, fwd: 0.5 }, state: "now" }] });
  await run(2500);
  const b = at();
  expect(moved(a)).toBeGreaterThan(0.6);
  expect(f.getSnapshot()).toMatchObject({ phase: "running", log: [{ state: "done" }] });
  await run(1500);
  expect(moved(b)).toBeLessThan(0.05);
});

it("the connection closes: hover at once", async () => {
  const f = await allow();
  pc.move(1, 1, 1.5);
  await run(500);
  pc.on.closed();
  await run(300);
  expect(f.getSnapshot().end).toBe("silent");
  expect(flight().auto).toBe(AutoAction.HOLD);
});

it("the program ends, lands, or the pilot takes the control back", async () => {
  let f = await allow();
  pc.order(OP.HOLD, 2);
  pc.order(OP.HOLD, 3);
  await run(300);
  expect(f.getSnapshot().end).toBe("pc");
  expect(pc.acks.map((a) => a.slice(1)).sort()).toEqual([[2, 0, 0], [3, 0, 0]]);
  f = await allow();
  f.stop();
  await run(200);
  pc.move(9, 3, 1);
  await run(300);
  expect(f.getSnapshot().end).toBe("user");
  expect(pc.acks.at(-1)).toEqual([OP.MOVE, 9, AckResult.REJECTED, 0]);
  f = await allow();
  pc.order(OP.LAND, 4);
  await run(300);
  expect(f.getSnapshot()).toMatchObject({ phase: "landing", log: [{ order: "land" }] });
  pc.mute = true;                                      // the landing goes on without the PC
  await run(8000);
  expect(f.getSnapshot().end).toBe("done");
  expect(flight().flags & FF.IN_AIR).toBe(0);
});

it("an order asked twice is flown once and gets one answer, with the last number", async () => {
  await allow();
  const a = at();
  pc.move(1, 5, 1);
  pc.move(2, 5, 1);
  await run(7000);
  expect(pc.acks).toEqual([[OP.MOVE, 2, AckResult.OK, 0]]);
  expect(moved(a)).toBeCloseTo(1, 1);
});

it("no PC there, or another code", async () => {
  pcLink.disconnect();
  const nobody = new PcLink(d, () => Promise.reject(new Error("refused")));
  await nobody.connect({ host: "x", port: 1, code: CODE });
  expect(nobody.getSnapshot()).toMatchObject({ phase: "off", trouble: "nobody" });
  const mute = new PcLink(d, async () => ({ write: () => undefined, close: () => undefined }));
  void mute.connect({ host: "x", port: 1, code: CODE });
  await run(16_000);
  expect(mute.getSnapshot().trouble).toBe("nobody");
  const wrong = new PcLink(d, pc.open);
  void wrong.connect({ host: "x", port: 1, code: "ABCDEFGHIJKLMNOQ" });
  await run(200);
  expect(wrong.getSnapshot().trouble).toBe("code");
});
