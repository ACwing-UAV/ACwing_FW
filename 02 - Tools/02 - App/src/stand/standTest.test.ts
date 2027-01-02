import { describe, expect, it } from "vitest";
import { eventText } from "../alerts/alerts";
import type { EventEntry } from "../link/drone";
import { EventCode } from "../protocol/ids";
import { blockers, lastFailure, phaseAt, results, spreadPct, TEST_S } from "./standTest";

const gain = (axis: number, g: number, err = 21) => (axis << 24) | (err << 16) | g;
/** newest first, as the link keeps them */
const list = (...e: [number, number][]) => e.map(([code, arg], i) => ({ code, arg, level: 0, text: "", at: 1000 + i, id: i } as EventEntry)).reverse();

describe("the test on the stand", () => {
  it("goes through its four parts", () => {
    expect([0, 2.9, 3.1, 5.5, 9, 99].map((t) => phaseAt(t).phase)).toEqual([0, 0, 1, 2, 3, 3]);
    expect(phaseAt(4).done).toEqual([1, 0.5, 0, 0]);
    expect(phaseAt(TEST_S).done).toEqual([1, 1, 1, 1]);
  });

  it("says what the drone would refuse", () => {
    const ok = { link: "connected", flight: { arm: 0, auto: 0, input: 1 }, checks: { ready: true }, attitude: { rollRight: 3, pitchUp: -9, yaw: 0 } } as unknown as Parameters<typeof blockers>[0];
    expect(blockers(ok)).toEqual([]);
    expect(blockers({ ...ok, link: "lost" })).toEqual(["link"]);
    expect(blockers({ ...ok, flight: null })).toEqual(["link"]);
    expect(blockers({ ...ok, attitude: { rollRight: 0, pitchUp: -11, yaw: 0 } })).toEqual(["angle"]);
    expect(blockers({ ...ok, attitude: { rollRight: NaN, pitchUp: 0, yaw: 0 } })).toEqual(["angle"]);
    expect(blockers({ ...ok, attitude: null, checks: null, flight: { ...ok.flight!, arm: 1, input: 2 } })).toEqual(["armed", "radio", "checks", "angle"]);
  });

  it("reads the results out of the events", () => {
    const e = list([EventCode.STAND_GAIN, gain(0, 1893)], [EventCode.STAND_LAG, (3100 << 16) | 460], [EventCode.ARMED, 0], [EventCode.STAND_GAIN, gain(1, 65535)]);
    const r = results(e);
    expect(r).toHaveLength(2);
    expect(r[0]).toMatchObject({ axis: "pitch", gain: 65535, lagMs: null });
    expect(r[1]).toMatchObject({ axis: "roll", gain: 1893, errPct: 2.1, lagMs: 31, delayMs: 4.6 });
    expect(results(e, 1002)).toHaveLength(1);
    expect(eventText(e[3], "en")).toBe("Roll: 1893 rad/s², fit error 2.1 %");
    expect(eventText(e[2], "en")).toBe("Motor lag 31.0 ms, delay 4.6 ms");
  });

  it("compares the last three of an axis", () => {
    const g = (...v: number[]) => results(list(...v.map((x) => [EventCode.STAND_GAIN, gain(0, x)] as [number, number])));
    expect(spreadPct(g(1000), "roll")).toBeNull();
    expect(spreadPct(g(1000, 1000, 1100), "pitch")).toBeNull();
    expect(spreadPct(g(950, 1050), "roll")).toBeCloseTo(10);
    expect(spreadPct(g(5000, 990, 1000, 1010), "roll")).toBeCloseTo(2);
  });

  it("shows a failure only while it is the last test", () => {
    const stop: [number, number] = [EventCode.STAND_ABORTED, 0x402], good: [number, number] = [EventCode.STAND_GAIN, gain(0, 1)];
    expect(lastFailure(list(good, stop))?.code).toBe(EventCode.STAND_ABORTED);
    expect(lastFailure(list(stop, good))).toBeNull();
    expect(lastFailure(list(stop), 5000)).toBeNull();
    expect(lastFailure([])).toBeNull();
  });
});
