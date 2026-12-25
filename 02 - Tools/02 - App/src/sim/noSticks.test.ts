import { describe, expect, it } from "vitest";
import { AutoAction as A } from "../protocol/ids";
import { NoSticks } from "./noSticks";

const base = { watched: true, link: true, stale: true, auto: A.NONE, dt: 0.02, hoverS: 5 };
/** steps until something starts; the time and the action */
function until(n: NoSticks, o: Partial<typeof base>, max = 60) {
  for (let t = 0.02; t < max; t += 0.02) { const a = n.step({ ...base, ...o }); if (a !== null) return { t, a }; }
  return null;
}

describe("no RC with the link up, as control/rc_gone.c", () => {
  it("HOLD, then LAND after fsHoverTime", () => {
    const n = new NoSticks();
    const h = until(n, {})!;
    expect(h.a).toBe(A.HOLD);
    expect(h.t).toBeCloseTo(0.26, 1);
    const l = until(n, { auto: A.HOLD })!;
    expect(l.a).toBe(A.LAND);
    expect(h.t + l.t).toBeCloseTo(5, 0);
  });
  it("sticks back during its hover: control back", () => {
    const n = new NoSticks();
    until(n, {});
    expect(n.step({ ...base, auto: A.HOLD, stale: false })).toBe(A.NONE);
  });
  it("a HOLD of the pilot has no limit; a silent app has its own failsafe", () => {
    expect(until(new NoSticks(), { auto: A.HOLD })).toBeNull();
    expect(until(new NoSticks(), { link: false })).toBeNull();
    expect(until(new NoSticks(), { watched: false })).toBeNull();
  });
});
