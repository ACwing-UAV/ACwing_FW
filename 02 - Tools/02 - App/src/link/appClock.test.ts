import { describe, expect, it } from "vitest";
import { AppClock, timeByte } from "./appClock";

describe("time of the app in RC and HEARTBEAT", () => {
  it("1..255 in steps of 10 ms, never 0", () => {
    expect([0, 9, 10, 2549, 2550].map(timeByte)).toEqual([1, 1, 2, 255, 1]);
    for (let ms = 0; ms < 6000; ms += 7) { expect(timeByte(ms)).toBeGreaterThan(0); expect(timeByte(ms)).toBeLessThan(256); }
  });

  const clocks = () => {
    const t = { steady: 5000, wall: 1_800_000_000_000 };
    return { t, c: new AppClock(() => t.steady, () => t.wall), pass(ms: number) { t.steady += ms; t.wall += ms; } };
  };

  it("counts the time that the phone slept", () => {
    const { t, c, pass } = clocks(), t0 = c.now();
    pass(1000);
    t.wall += 4000;                                              // the steady clock stood still
    expect(c.now() - t0).toBe(5000);
    pass(40);
    expect(c.now() - t0).toBe(5040);
  });

  it("never goes back when the system sets the wall clock", () => {
    const { t, c, pass } = clocks(), t0 = c.now();
    t.wall -= 60_000;
    pass(40);
    expect(c.now() - t0).toBe(40);
  });

  it("the page loaded again goes on with the same time", () => {
    const { t, c } = clocks(), before = c.byte();
    t.steady = 0;                                                // performance.now() starts again
    expect(new AppClock(() => t.steady, () => t.wall).byte()).toBe(before);
  });
});
