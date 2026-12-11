import { describe, expect, it } from "vitest";
import { tapeTicks } from "./tape";

describe("value tape scale", () => {
  it("ticks around the value, higher values above (negative y), majors every N steps", () => {
    const t = tapeTicks(1.2, 0.5, 2, 100, 120);          // 1.2 m, a tick every 0.5 m, 100 px/m, ±120 px
    expect(t.map((k) => k.value)).toEqual([0, 0.5, 1, 1.5, 2]);
    const one = t.find((k) => k.value === 1)!;
    expect(one.y).toBeCloseTo(20);                        // 0.2 m below the read-out
    expect(t.find((k) => k.value === 2)!.y).toBeCloseTo(-80);
    expect(t.filter((k) => k.major).map((k) => k.value)).toEqual([0, 1, 2]);
  });
  it("leaves out values under min (no negative height on the altitude tape)", () => {
    expect(tapeTicks(0.1, 0.5, 2, 100, 120, 0).map((k) => k.value)).toEqual([0, 0.5, 1]);
  });
  it("negative values for the climb tape, no floating-point residue", () => {
    const t = tapeTicks(-0.3, 0.1, 5, 100, 50);
    expect(t[0].value).toBe(-0.8);
    expect(t.some((k) => k.value === -0.5 && k.major)).toBe(true);
    expect(t.every((k) => String(k.value).length <= 4)).toBe(true);
  });
  it("no ticks for a bad scale or value", () => {
    expect(tapeTicks(NaN, 1, 1, 10, 100)).toEqual([]);
    expect(tapeTicks(1, 0, 1, 10, 100)).toEqual([]);
  });
});
