import { describe, expect, it } from "vitest";
import { Cmd } from "../protocol/commands";
import { AckResult, CheckId, CheckState, PARAM_BY_KEY, Reason } from "../protocol/ids";
import { FRAME_VALUES, Frame, frameReady, thrustTop } from "../protocol/frameProfile";
import { SimDrone } from "./simDrone";
import * as i18n from "../i18n/it";

interface Inside { exec(op: number, r: unknown): [number, number]; p(key: string): number; checks(): { ready: boolean; items: { id: number; state: number; value: number }[] }; params: Map<number, number>; armed: boolean }

const start = () => { const d = new SimDrone("indoor"); return { d, p: d as unknown as Inside }; };
const set = (d: SimDrone, key: string, v: number, seq = 1) => d.command(Cmd.paramSet(seq, PARAM_BY_KEY[key].id, v));

describe("frame profile, as control/frame.c", () => {
  it("the values are inside the range of their parameters", () => {
    for (const values of Object.values(FRAME_VALUES)) for (const [key, v] of Object.entries(values)) {
      expect(v).toBeGreaterThanOrEqual(PARAM_BY_KEY[key].min);
      expect(v).toBeLessThanOrEqual(PARAM_BY_KEY[key].max);
    }
  });
  it("ready: a frame, the cells, and a pack that does not deny them", () => {
    expect([frameReady(0, 4), frameReady(1, 0), frameReady(1, 4), frameReady(1, 4, 4.36), frameReady(1, 4, 6.3)]).toEqual([false, false, true, true, false]);
  });
  it("the motor limit holds on a sagging pack", () => {
    expect(thrustTop(0.8, 0.35, 4.2)).toBeCloseTo(0.744, 3);
    expect(thrustTop(1, 1, 3.7)).toBeCloseTo((3.7 / 4.2) ** 2, 5);
  });
  it("choosing the frame writes its values; without one the check fails", () => {
    const { d, p } = start();
    set(d, "frame", Frame.B1);
    for (const [key, v] of Object.entries(FRAME_VALUES[Frame.B1])) expect(p.p(key), key).toBeCloseTo(v, 5);
    d.command(Cmd.paramDefaults(2));
    expect(p.p("motorMax")).toBeCloseTo(0.8, 5);
    const c = p.checks();
    expect(c.ready).toBe(false);
    expect(c.items.find((i) => i.id === CheckId.THRUST)).toMatchObject({ state: CheckState.FAIL, value: 0 });
  });
  it("the reason has a text", () => { expect(JSON.stringify(i18n)).toContain("scegli il telaio"); expect([AckResult.REJECTED, Reason.NO_FRAME]).toEqual([1, 26]); });
});
