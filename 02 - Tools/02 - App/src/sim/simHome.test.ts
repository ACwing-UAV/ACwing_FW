import { describe, expect, it } from "vitest";
import { AutoAction, EventCode, FlightMode, OP, PARAM_BY_KEY } from "../protocol/ids";
import { Cmd } from "../protocol/commands";
import { SimDrone } from "./simDrone";
import { fenceCut, homeEta } from "./simHome";

type Priv = { posN: number; posE: number; heading: number; alt: number; auto: number; mode: number; armed: boolean; inAir: boolean; failsafe: number; homeSet: boolean;
  event(level: number, code: number, text: string, arg?: number): void };

function flying(posN: number, set: Record<string, number> = {}) {
  const d = new SimDrone("outdoor"), p = d as unknown as Priv, events: string[] = [], event = p.event;
  p.event = (l, c, x, arg) => { events.push(`${c}:${arg ?? ""}`); event.call(p, l, c, x, arg); };
  d.onSubscribe();
  Object.entries(set).forEach(([k, v], i) => d.command(Cmd.paramSet(i + 1, PARAM_BY_KEY[k].id, v)));
  p.heading = 0; p.armed = p.inAir = p.homeSet = true; p.alt = 5; p.mode = FlightMode.POS_HOLD; p.posN = posN;
  return { d, p, events };
}
const fly = (d: SimDrone, s: number, pitch = 0) => { for (let i = 0; i < s * 50; i++) { if (i % 2 === 0) d.command(Cmd.rc(0, { throttle: 0, yaw: 0, pitch, roll: 0, buttons: 0 })); d.tick(0.02); } };
const rth = (d: SimDrone) => d.command(Uint8Array.of(OP.RTH, 9));

describe("return to home, as control/rth.c", () => {
  it("climbs, flies home, lands there", () => {
    const { d, p, events } = flying(60, { rthAlt: 12 });
    rth(d); fly(d, 1); expect(p.auto).toBe(AutoAction.RTH);
    let top = 0;
    for (let i = 0; i < 80 && p.inAir; i++) { fly(d, 1); top = Math.max(top, p.alt); }
    expect(top).toBeGreaterThan(11); expect(top).toBeLessThan(13);
    expect(p.inAir).toBe(false);
    expect(Math.hypot(p.posN, p.posE)).toBeLessThan(2);
    expect(events).toContain(`${EventCode.RTH_STARTED}:`);
  });
  it("near home it lands at once; the pitch stick cancels it", () => {
    const near = flying(3); rth(near.d); fly(near.d, 0.2); expect(near.p.auto).toBe(AutoAction.LAND);
    const far = flying(60); fly(far.d, 0.2, 600); rth(far.d); fly(far.d, 0.5, 600); expect(far.p.auto).toBe(AutoAction.RTH);   // pushed before
    fly(far.d, 0.2); fly(far.d, 0.2, 600); expect(far.p.auto).toBe(AutoAction.NONE);
  });
  it.each([[1, AutoAction.LAND], [2, AutoAction.RTH]])("critical battery, battCritAct %i", (a, auto) => {
    const { d, p } = flying(60, { battCritAct: a });
    const batt = d as unknown as { vbat(): number; cells: number };
    batt.vbat = () => 3.4 * batt.cells;
    for (let i = 0; i < 60 && p.auto === AutoAction.NONE; i++) fly(d, 0.1);
    expect(p.auto).toBe(auto);
  });
  it("the time to be home", () => {
    expect(homeEta({ n: 50, e: 0, alt: 3, rthAlt: 15, maxAlt: 60, vMax: 8, climb: 2 }, 0.5)).toBeCloseTo(6 + 10 + 5 / 1.5 + 20, 1);
  });
});

describe("largest distance, as control/dist_fence.c", () => {
  it.each([FlightMode.POS_HOLD, FlightMode.ALT_HOLD])("mode %i: stops at the limit, in POS_HOLD, told once", (mode) => {
    const { d, p, events } = flying(0, { gfMaxDist: 40 });
    p.mode = mode;
    fly(d, 25, 1000);
    expect(p.posN).toBeGreaterThan(36); expect(p.posN).toBeLessThan(42);
    expect(p.mode).toBe(FlightMode.POS_HOLD);
    expect(p.failsafe & 8).toBe(8);
    expect(events.filter((e) => e === `${EventCode.GEOFENCE_BREACH}:2`).length).toBe(1);
    fly(d, 4, -1000); expect(p.posN).toBeLessThan(34); expect(p.failsafe & 8).toBe(0);
  });
  it.each([[1, AutoAction.HOLD], [2, AutoAction.RTH]])("gfAction %i", (a, auto) => {
    const { d, p } = flying(30, { gfMaxDist: 40, gfAction: a });
    fly(d, 6, 1000); expect(p.auto).toBe(auto);
  });
  it("only the part away from home is cut", () => {
    expect(fenceCut(3, 2, 39, 0, 40)).toEqual([2, 2]);
    expect(fenceCut(-3, 2, 50, 0, 40)).toEqual([-3, 2]);
  });
});
