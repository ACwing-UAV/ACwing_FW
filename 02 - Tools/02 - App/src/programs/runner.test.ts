/** Programs on the simulated drone, over the real protocol. */
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Drone } from "../link/drone";
import { neutral } from "../link/rcGate";
import { ArmState, AutoAction, FF, OP, Reason } from "../protocol/ids";
import { SimTransport } from "../sim/simTransport";
import { EXAMPLES, startWith } from "./examples";
import type { Block, Program } from "./program";
import { Runner } from "./runner";
import { Tryout } from "./tryout";

let d: Drone, link: SimTransport;
const run = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const flight = () => d.getSnapshot().flight!;
const at = () => { const s = link.drone as unknown as { posN: number; posE: number; heading: number; alt: number }; return { n: s.posN, e: s.posE, alt: s.alt, heading: s.heading }; };
const b = (type: string, fields: Block["fields"] = {}): Block => ({ type, fields });
const FAR = startWith(b("aw_takeoff", { H: 1 }), b("aw_move", { DIR: "forward", M: 3 }), b("aw_land"));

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
}, 20_000);
afterEach(async () => { await d.disconnect(); vi.useRealTimers(); });

async function up() { const t = d.takeoff(1); await run(4000); await t; expect(flight().auto).toBe(AutoAction.NONE); }
async function fly(p: Program, radius = 5) { await up(); const r = new Runner(d, p, radius); void r.start(); await run(300); return r; }

it("the square: every order once, back at the start, landed", async () => {
  await up();
  const a = at(), seen: string[] = [], r = new Runner(d, EXAMPLES.square, 2);
  r.subscribe(() => { const o = r.getSnapshot().order; if (o && seen.length < r.getSnapshot().n) seen.push(o.op); });
  void r.start();
  await run(45_000);
  expect(r.getSnapshot()).toMatchObject({ phase: "ended", end: "done", n: 10 });
  expect(seen).toEqual(["takeoff", "move", "turn", "move", "turn", "move", "turn", "move", "turn", "land"]);
  expect(Math.hypot(at().n - a.n, at().e - a.e)).toBeLessThan(0.15);
  const far = Math.max(...r.track.trail.map((p) => Math.hypot(p.fwd, p.right)));
  expect(far).toBeGreaterThan(1.3);
  expect(far).toBeLessThan(1.55);
  expect(flight().flags & FF.IN_AIR).toBe(0);
});

it("the pilot stops it: the drone hovers and nothing else is sent", async () => {
  const r = await fly(FAR);
  await run(1500);
  r.stop();
  await run(1500);
  expect(r.getSnapshot()).toMatchObject({ phase: "ended", end: "user" });
  expect(flight().auto).toBe(AutoAction.HOLD);
  const p = at();
  await run(5000);
  expect(Math.hypot(at().n - p.n, at().e - p.e)).toBeLessThan(0.05);
});

it("a stick ends it", async () => {
  const r = await fly(FAR);
  await run(1000);
  d.setRc({ ...neutral(0), roll: 600 });
  await run(400);
  expect(r.getSnapshot().end).toBe("sticks");
  expect(flight().auto).toBe(AutoAction.NONE);
});

it("an order out of the circle is refused: hover", async () => {
  const r = await fly(FAR, 2);
  await run(1000);
  expect(r.getSnapshot().end).toEqual({ refused: Reason.OUT_OF_RANGE });
  expect(flight().auto).toBe(AutoAction.HOLD);
});

it("no answer, no flight: GUIDED is refused on the ground", async () => {
  const r = new Runner(d, FAR, 5);
  void r.start();
  await run(300);
  expect(r.getSnapshot().end).toEqual({ refused: Reason.NOT_ARMED });
});

it("a lost 'done' is asked for again, and the order is not flown twice", async () => {
  const sim = link.drone as unknown as { event: (...a: unknown[]) => void };
  const real = sim.event.bind(link.drone);
  let lost = 0;
  sim.event = (...a) => { if (a[1] === 62 && !lost++) return; real(...a); };
  await up();
  const a = at(), r = new Runner(d, startWith(b("aw_move", { DIR: "forward", M: 1 }), b("aw_land")), 5);
  void r.start();
  await run(20_000);
  expect(lost).toBeGreaterThan(1);
  expect(r.getSnapshot().end).toBe("done");
  expect(Math.hypot(at().n - a.n, at().e - a.e)).toBeCloseTo(1, 1);
});

it("the link closes: the program is over, also when the link comes back", async () => {
  const r = await fly(FAR);
  link.outage(2000);
  await run(4000);
  expect(r.getSnapshot()).toMatchObject({ phase: "ended", end: "other" });
  expect(flight().auto).not.toBe(AutoAction.GUIDED);
});

it("without a landing it hovers and says so", async () => {
  const r = await fly(startWith(b("aw_hover", { S: 1 })));
  await run(1500);
  expect(r.getSnapshot().end).toBe("hangs");
  expect(flight().arm).toBe(ArmState.ARMED);
  expect(flight().auto).toBe(AutoAction.HOLD);
});

it("LAND takes back an order that waits for its answer", async () => {
  const r = await fly(FAR);
  link.stuckWrites = 0;
  const landing = r.land();
  await run(100);
  await landing;
  await run(200);
  expect(r.getSnapshot().end).toBe("land");
  expect(d.pending).not.toContain(OP.MOVE);
  expect(flight().auto).toBe(AutoAction.LAND);
});

it("the try-out flies a drone of its own", async () => {
  const seen: Runner[] = [], t = new Tryout(EXAMPLES.stairs, { heightM: 0.6, radiusM: 2, indoor: true, top: 2 }, (r) => seen.push(r));
  const started = t.start();
  await run(45_000);
  await started;
  expect(seen).toHaveLength(1);
  expect(seen[0].getSnapshot()).toMatchObject({ phase: "ended", end: "done" });
  expect(flight().auto).toBe(AutoAction.NONE);
  await t.close();
});
