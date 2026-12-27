import { describe, expect, it } from "vitest";
import { ArmState, FF } from "../protocol/ids";
import { distance, project } from "./geo";
import { FlightTrack, type Source } from "./track";

const HOME = { lat: 45, lon: 9 };
/** what the drone sends when it is `dist` metres from `home` in the direction `dir`; FLIGHT late by `lag` metres */
function at(dist: number, dir = 90, o: { armed?: boolean; fix?: number; speed?: number; lag?: number; home?: typeof HOME; zero?: boolean } = {}): Source {
  const p = project(o.home ?? HOME, dir, dist);
  return {
    transport: "sim", deviceName: "", caps: null,
    nav: { fix: o.fix ?? 3, lat: o.zero ? 0 : p.lat, lon: o.zero ? 0 : p.lon },
    flight: { arm: o.armed === false ? ArmState.DISARMED : ArmState.ARMED, flags: FF.HOME_SET, homeDistM: Math.round(Math.max(0, dist - (o.lag ?? 0))),
      homeBearingDeg: (dir + 180) % 360, groundSpeedMs: o.speed ?? 0 },
  } as unknown as Source;
}

describe("track and home", () => {
  it("finds home from distance and direction, and holds it while the drone flies fast", () => {
    const T = new FlightTrack();
    T.update(at(0));
    for (let d = 1; d < 300; d += 2) {
      T.update(at(d, 70, { speed: 10, lag: 3 }));
      expect(distance(T.home!, HOME)).toBeLessThan(1);
    }
  });
  it("app opened in flight: home becomes better when the drone slows down", () => {
    const T = new FlightTrack();
    T.update(at(200, 90, { speed: 10, lag: 8 }));
    expect(distance(T.home!, HOME)).toBeGreaterThan(5);
    T.update(at(200, 90, { speed: 0 }));
    expect(distance(T.home!, HOME)).toBeLessThan(1);
  });
  it("follows a home that the drone has set elsewhere", () => {
    const T = new FlightTrack(), other = project(HOME, 0, 60);
    T.update(at(0));
    for (let i = 0; i < 6; i++) T.update(at(5, 90, { home: other, speed: 1 }));
    expect(distance(T.home!, other)).toBeLessThan(2);
  });
  it("no fix, or 0/0: the last position stays, marked as old", () => {
    const T = new FlightTrack();
    T.update(at(50));
    const p = T.position;
    for (const bad of [at(90, 90, { fix: 2 }), at(90, 90, { fix: 0xff }), at(90, 90, { zero: true })]) {
      T.update(bad);
      expect(T.fixed).toBe(false);
      expect(T.position).toEqual(p);
    }
  });
  it("a track for each flight, only while armed, never too long", () => {
    const T = new FlightTrack();
    T.update(at(10, 90, { armed: false }));
    expect(T.points).toHaveLength(0);
    for (let i = 0; i < 5000; i++) T.update(at(100 + 100 * Math.sin(i / 30), i));
    expect(T.points.length).toBeGreaterThan(400);
    expect(T.points.length).toBeLessThanOrEqual(1000);
    T.update(at(0, 90, { armed: false }));
    expect(T.points.length).toBeGreaterThan(400);     // still to be seen after the landing
    T.update(at(0));
    expect(T.points).toHaveLength(1);
  });
});
