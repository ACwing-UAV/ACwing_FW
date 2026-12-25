import { describe, expect, it } from "vitest";
import { Cmd } from "../protocol/commands";
import { timeByte } from "../link/appClock";
import { AutoAction } from "../protocol/ids";
import { AppTime } from "./appTime";
import { SimDrone } from "./simDrone";

/** the cases of test_app_time.c */
describe("delay of a frame", () => {
  const phone = (t: number) => timeByte(t + 123_456);
  const started = () => { const a = new AppTime(); for (let t = 0; t < 2000; t += 40) a.late(phone(t), t + 20, false); return a; };

  it("each frame of a burst has its own delay", () => {
    const a = started();
    for (let t = 2000; t < 3000; t += 40) expect(Math.abs(a.late(phone(t), 3000, false) - (3000 - t - 20))).toBeLessThanOrEqual(20);
    expect(a.late(phone(3000), 3020, false)).toBeLessThanOrEqual(10);
  });

  it("no time: no delay", () => expect(started().late(0, 9000, false)).toBe(0));

  it("the clock of the app stood still: forgiven after 3 s, only when disarmed", () => {
    const run = (disarmed: boolean) => {
      const a = started();
      let late = 0;
      for (let t = 3000; t < 7000; t += 40) late = a.late(phone(t - 1000), t + 20, disarmed);
      return late;
    };
    expect(run(false)).toBeGreaterThan(900);
    expect(run(true)).toBeLessThanOrEqual(10);
  });
});

describe("the simulator with frames held on the way", () => {
  type Peek = { auto: number; inAir: boolean; t: number; rc: { yaw: number } };
  const stick = (yaw: number) => ({ throttle: 0, yaw, pitch: 0, roll: 0, buttons: 0 });

  it("test 10: held for 1 s, then released: sticks not used, the landing starts", () => {
    const d = new SimDrone("indoor"), p = d as unknown as Peek;
    d.onSubscribe();
    const ms = () => p.t * 1000;
    const fly = (s: number, hold = false) => {
      const held: Uint8Array[] = [];
      for (let k = 0; k < s * 100; k++) {
        if (k % 4 === 0) { const f = Cmd.rc(timeByte(ms()), stick(hold ? 900 : 0)); if (hold) held.push(f); else d.command(f); }
        d.tick(0.01); d.drain();
      }
      return held;
    };
    fly(1);
    d.command(Cmd.arm(1)); fly(0.5);
    d.command(Cmd.takeoff(2, 1)); fly(5);
    expect(p.inAir).toBe(true);
    const held = fly(1.2, true);
    held.slice(0, 20).forEach((f) => d.command(f));               // all older than 0.25 s
    d.tick(0.01);
    expect(p.rc.yaw).toBe(0);
    expect(p.auto).toBe(AutoAction.LAND);
  });
});
