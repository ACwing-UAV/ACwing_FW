import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Cmd, type RcInput } from "../protocol/commands";
import { OP } from "../protocol/ids";
import { Drone, drone } from "./drone";
import { GATE_MAX_AGE_MS, neutral, RcGate, STALL_RESUME_MS } from "./rcGate";
import type { Transport } from "./transport";

const rc = (p: Partial<RcInput> = {}): RcInput => ({ ...neutral(0), ...p });
const DEFLECTED = rc({ pitch: 841, roll: 841 });

function setup(mayRelease?: (centred: boolean) => boolean) {
  const clock = { t: 5_000 };
  const g = new RcGate(() => clock.t, mayRelease);
  const frame = (v: RcInput, thr = 0) => { g.drawn(); g.read(v, thr); };
  return { clock, g, frame };
}

describe("RcGate (HANDOVER_INDOOR A4)", () => {
  it("closed until the page has drawn and the inputs were read", () => {
    const { g } = setup();
    expect(g.open).toBe(false);
    g.read(DEFLECTED);
    expect(g.rc()).toBeNull();
    g.drawn();
    expect(g.open).toBe(true);
    expect(g.rc()).toEqual(DEFLECTED);
  });

  it("closes when the last drawn frame is older than the limit", () => {
    const { g, clock, frame } = setup();
    frame(DEFLECTED);
    clock.t += GATE_MAX_AGE_MS;
    expect(g.rc()).toEqual(DEFLECTED);
    clock.t += 1;
    expect(g.rc()).toBeNull();
    expect(g.open).toBe(false);
  });

  it("a finger that holds still is fresh: the age is that of the reading", () => {
    const { g, clock, frame } = setup();
    for (let i = 0; i < 600; i++) { frame(DEFLECTED); clock.t += 16; }
    expect(g.rc()).toEqual(DEFLECTED);
  });

  it("the page draws but the inputs are not read any more: no RC", () => {
    const { g, clock, frame } = setup();
    frame(DEFLECTED);
    for (let i = 0; i < 20; i++) { clock.t += 16; g.drawn(); }
    expect(g.open).toBe(true);
    expect(g.rc()).toBeNull();
  });

  it("a stall up to the limit resumes by itself with the real sticks", () => {
    const { g, clock, frame } = setup();
    frame(DEFLECTED);
    clock.t += STALL_RESUME_MS;
    expect(g.rc()).toBeNull();
    frame(DEFLECTED);
    expect(g.held).toBe(false);
    expect(g.rc()).toEqual(DEFLECTED);
  });

  it("after a longer stall RC is neutral until the sticks are centred, whichever of drawing and reading comes first", () => {
    for (const drawFirst of [true, false]) {
      const { g, clock } = setup();
      const frame = (v: RcInput) => { if (drawFirst) { g.drawn(); g.read(v); } else { g.read(v); g.drawn(); } };
      frame(DEFLECTED);
      clock.t += STALL_RESUME_MS + 1;
      frame(DEFLECTED);
      for (let i = 0; i < 100; i++) { clock.t += 16; frame(DEFLECTED); expect(g.rc()).toEqual(neutral(0)); }
      clock.t += 16; frame(rc({ throttle: 400 }));          // climbing is not centred either
      expect(g.held).toBe(true);
      clock.t += 16; frame(rc({ throttle: -60, yaw: 30 })); // a gamepad at rest is never exactly 0
      expect(g.held).toBe(false);
      clock.t += 16; frame(DEFLECTED);
      expect(g.rc()).toEqual(DEFLECTED);
    }
  });

  it("a collective on the ground: neutral is the bottom, and only the bottom releases", () => {
    const { g, clock, frame } = setup();
    frame(rc({ throttle: -300 }), -1000);
    clock.t += 5_000;
    frame(rc({ throttle: 0 }), -1000);
    expect(g.rc()).toEqual(neutral(-1000));
    clock.t += 16; frame(rc({ throttle: -1000 }), -1000);
    expect(g.held).toBe(false);
  });

  it("grip lost: neutral at once, no age renewed, no hold released", () => {
    const { g, clock, frame } = setup();
    frame(DEFLECTED);
    clock.t += 100;
    g.rest(0);
    expect(g.rc()).toEqual(neutral(0));
    clock.t += GATE_MAX_AGE_MS - 99;
    expect(g.rc()).toBeNull();
    frame(DEFLECTED); g.hold(); g.rest(0);
    expect(g.held).toBe(true);
  });

  it("clock set back or forward: never blind RC; back: held", () => {
    const { g, clock, frame } = setup();
    frame(DEFLECTED);
    clock.t -= 60_000;
    expect(g.rc()).toBeNull();
    frame(DEFLECTED);
    expect(g.rc()).toEqual(neutral(0));
    clock.t += 120_000;
    expect(g.rc()).toBeNull();
  });

  it("hook for the Resume button: hold() and a release condition of its own", () => {
    let pressed = false;
    const { g, clock, frame } = setup((centred) => centred && pressed);
    frame(rc()); g.hold();
    clock.t += 16; frame(rc());
    expect(g.held).toBe(true);
    pressed = true;
    clock.t += 16; frame(rc());
    expect(g.held).toBe(false);
  });

  it("cockpit closed and opened again: not a stall", () => {
    const { g, clock, frame } = setup();
    frame(rc()); g.read(null);
    for (let i = 0; i < 200; i++) { clock.t += 16; g.drawn(); }
    expect(g.rc()).toBeNull();
    frame(DEFLECTED);
    expect(g.held).toBe(false);
  });
});

/** Records what is written; it never answers. */
class Recorder implements Transport {
  readonly kind = "sim" as const;
  readonly deviceName = "recorder";
  ops: number[] = [];
  last: Uint8Array | null = null;
  async open() {}
  async write(b: Uint8Array) { this.ops.push(b[0]); this.last = b; }
  async close() {}
  async rssi() { return null; }
  async mtu() { return null; }
}

describe("link timer behind the gate", () => {
  beforeEach(() => { vi.useFakeTimers(); });
  afterEach(() => { vi.useRealTimers(); });
  const stream = (r: Recorder) => r.ops.filter((o) => o === OP.RC || o === OP.HEARTBEAT);

  it("the drone of the app has a gate", () => expect(drone.gate).toBeInstanceOf(RcGate));

  it("RC at 25 Hz while the page draws, then silence within the limit: no RC, and no HEARTBEAT in its place", async () => {
    const gate = new RcGate();
    const d = new Drone(gate), r = new Recorder();
    await d.connect(r);
    for (let i = 0; i < 50; i++) { gate.drawn(); d.setRc(DEFLECTED); await vi.advanceTimersByTimeAsync(20); }
    expect(stream(r).length).toBeGreaterThanOrEqual(24);
    expect(r.last).toEqual(Cmd.rc(r.last![1], DEFLECTED));
    expect(r.last![1]).toBeGreaterThan(0);                        // with the time of the app
    r.ops = [];
    await vi.advanceTimersByTimeAsync(3000);
    expect(stream(r).length).toBeLessThanOrEqual(GATE_MAX_AGE_MS / 40);
    await d.disconnect();
  });

  it("HEARTBEAT (cockpit closed) only while the page draws", async () => {
    const gate = new RcGate();
    const d = new Drone(gate), r = new Recorder();
    await d.connect(r);
    for (let i = 0; i < 50; i++) { gate.drawn(); await vi.advanceTimersByTimeAsync(20); }
    expect(stream(r).length).toBeGreaterThanOrEqual(4);
    r.ops = [];
    await vi.advanceTimersByTimeAsync(3000);
    expect(stream(r).length).toBeLessThanOrEqual(1);
    await d.disconnect();
  });
});
