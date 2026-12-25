import { describe, expect, it } from "vitest";
import { Model } from "../protocol/ids";
import { indoorDrone, killRule } from "./killRule";

describe("how the motor stop is asked for", () => {
  it("indoor: 0.5 s and no confirmation, whatever the setting", () => {
    for (const inAir of [true, false]) expect(killRule(true, inAir, true)).toEqual({ holdMs: 500, confirm: false });
  });
  it("outdoor: 2 s; confirmation in the air if the setting asks for it", () => {
    expect(killRule(false, true, true)).toEqual({ holdMs: 2000, confirm: true });
    expect(killRule(false, true, false)).toEqual({ holdMs: 2000, confirm: false });
    expect(killRule(false, false, true)).toEqual({ holdMs: 2000, confirm: false });
  });
  it("indoor comes from CAPS; before it, the longer rule", () => {
    expect(indoorDrone({ model: Model.INDOOR })).toBe(true);
    expect(indoorDrone({ model: Model.OUTDOOR })).toBe(false);
    expect(indoorDrone(null)).toBe(false);
  });
});
