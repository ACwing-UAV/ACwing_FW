import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ControlLease, HOLD_AFTER_MS, HOLD_EVERY_MS, SILENCE_MS, type LeaseState } from "./controlLease";
import { Drone } from "./drone";
import { neutral, RcGate } from "./rcGate";
import { SimTransport } from "../sim/simTransport";
import type { SimModel } from "../sim/simDrone";
import type { FlightMsg } from "../protocol/messages";
import { ArmState, AutoAction, FF, FlightMode, FS, InputSource, OP } from "../protocol/ids";

const flight = (p: Partial<FlightMsg> = {}): FlightMsg => ({
  arm: ArmState.ARMED, mode: FlightMode.POS_HOLD, auto: AutoAction.NONE, failsafe: 0, flags: FF.IN_AIR, input: InputSource.APP,
  flightTimeS: 10, altRelM: 1, vzMs: 0, groundSpeedMs: 0, headingDeg: 0, homeDistM: null, homeBearingDeg: 0, rthEtaS: null, ...p,
});

describe("ControlLease", () => {
  function setup(indoor: boolean | null = true) {
    const clock = { t: 10_000 }, area = { indoor };
    const states: LeaseState[] = [];
    const n = { holds: 0, landed: 0 };
    const l = new ControlLease({ indoor: () => area.indoor, hold: () => { n.holds++; }, changed: (s) => states.push(s), landed: () => { n.landed++; } }, () => clock.t);
    const phase = () => states.at(-1)?.phase ?? "held";
    /** the drone reports every 100 ms for this long, and hears a HEARTBEAT */
    const report = (ms: number, f: FlightMsg) => { for (let t = 0; t < ms; t += 100) { clock.t += 100; l.beforeSend(); l.flight(f); } };
    return { clock, area, states, n, l, phase, report };
  }

  it("a silence longer than the failsafe of the drone takes control away; a shorter one does not", () => {
    const { l, clock, phase, report } = setup();
    report(300, flight());
    clock.t += SILENCE_MS;
    l.beforeSend();
    expect(l.mayRc).toBe(true);
    clock.t += SILENCE_MS + 1000;
    l.beforeSend();
    expect(l.mayRc).toBe(false);
    expect(phase()).toBe("waiting");
  });

  it("says why and how long", () => {
    const { l, clock, states, report } = setup();
    report(100, flight());
    clock.t += 2000;
    l.beforeSend();
    expect(states.at(-1)).toEqual({ phase: "waiting", why: "app", lostMs: 2000 });
    l.newLink(4200);
    expect(states.at(-1)).toEqual({ phase: "waiting", why: "link", lostMs: 4200 });
  });

  it("the drone reports the app-link failsafe: the same, whatever the app believes to have sent", () => {
    const { l, report } = setup();
    report(300, flight());
    report(100, flight({ failsafe: FS.APP_LINK, auto: AutoAction.HOLD }));
    expect(l.mayRc).toBe(false);
  });

  it.each([
    ["outdoor rules", false, {}],
    ["ELRS radio in control", true, { input: InputSource.ELRS }],
    ["armed on the ground", true, { flags: FF.LANDED }],
    ["disarmed", true, { arm: ArmState.DISARMED, flags: FF.LANDED }],
  ] as const)("%s: nothing is taken away", (_name, indoor, p) => {
    const { l, clock, n, report } = setup(indoor);
    report(300, flight(p));
    clock.t += 5000;
    l.beforeSend();
    l.newLink(5000);
    report(1000, flight(p));
    expect(l.mayRc).toBe(true);
    expect(n).toEqual({ holds: 0, landed: 0 });
  });

  it("HOLD when the drone reports no automatic action, not on the first old frame, repeated while needed", () => {
    const { l, n, report } = setup();
    l.newLink(null);
    report(HOLD_AFTER_MS, flight());
    expect(n.holds).toBe(0);
    report(100, flight());
    expect(n.holds).toBe(1);
    report(HOLD_EVERY_MS, flight());
    expect(n.holds).toBe(2);
    report(2000, flight({ auto: AutoAction.HOLD }));
    expect(n.holds).toBe(2);
  });

  it.each([AutoAction.LAND, AutoAction.RTH, AutoAction.TAKEOFF, AutoAction.HOLD])("automatic action %i: no HOLD over it", (auto) => {
    const { l, n, report } = setup();
    l.newLink(null);
    report(200, flight());                          // buffered before the interruption
    report(3000, flight({ auto }));
    expect(n.holds).toBe(0);
  });

  it("resume sends the reported mode; RC only after the ACK", async () => {
    const { l, phase, report } = setup();
    l.newLink(null);
    report(200, flight({ auto: AutoAction.LAND, mode: FlightMode.ALT_HOLD }));
    let ack = () => undefined as void;
    const setMode = vi.fn(() => new Promise<void>((r) => { ack = r; }));
    const p = l.resume(setMode);
    expect(setMode).toHaveBeenCalledWith(FlightMode.ALT_HOLD);
    expect(phase()).toBe("resuming");
    expect(l.mayRc).toBe(false);
    expect(await l.resume(setMode)).toBe(false);    // a second tap
    expect(setMode).toHaveBeenCalledTimes(1);
    ack();
    expect(await p).toBe(true);
    expect(l.mayRc).toBe(true);
  });

  it("refused: control is still away, and can be asked for again", async () => {
    const { l, phase, report } = setup();
    l.newLink(null);
    report(200, flight());
    await expect(l.resume(() => Promise.reject(new Error("no")))).rejects.toThrow("no");
    expect(phase()).toBe("waiting");
    expect(l.canResume).toBe(true);
  });

  it("interrupted again while the ACK is on its way: the late ACK gives nothing back", async () => {
    const { l, phase, report } = setup();
    l.newLink(null);
    report(200, flight());
    let ack = () => undefined as void;
    const p = l.resume(() => new Promise<void>((r) => { ack = r; }));
    l.interrupt("app", null);
    ack();
    expect(await p).toBe(false);
    expect(phase()).toBe("waiting");
    expect(l.mayRc).toBe(false);
  });

  it("no resume while the drone still misses the app, or while its answer is old", () => {
    const { l, clock, report } = setup();
    l.newLink(null);
    report(200, flight({ failsafe: FS.APP_LINK, auto: AutoAction.LAND }));
    expect(l.canResume).toBe(false);
    report(100, flight({ auto: AutoAction.LAND }));
    expect(l.canResume).toBe(true);
    clock.t += 1100;
    expect(l.canResume).toBe(false);
  });

  it("landed meanwhile: over, and said once", () => {
    const { l, n, report } = setup();
    l.newLink(null);
    report(200, flight({ auto: AutoAction.LAND }));
    report(500, flight({ flags: FF.LANDED }));
    expect(l.mayRc).toBe(true);
    expect(n.landed).toBe(1);
  });

  it("the radio takes over, or the drone turns out to be outdoor: over, in silence", () => {
    const a = setup();
    a.l.newLink(null);
    a.report(200, flight());
    a.report(100, flight({ input: InputSource.ELRS }));
    expect(a.l.mayRc).toBe(true);
    const b = setup(null);
    b.l.newLink(null);
    b.report(200, flight());
    expect(b.l.mayRc).toBe(false);                  // flying, area not known yet
    b.area.indoor = false;
    b.report(100, flight());
    expect(b.l.mayRc).toBe(true);
    expect(a.n.landed + b.n.landed + b.n.holds).toBe(0);
  });
});

/* ---- the real session on the simulator ---- */
const run = (ms: number) => vi.advanceTimersByTimeAsync(ms);
type Peek = { t: number; rcT: number; lastAppMsg: number; armed: boolean; inAir: boolean; auto: number; mode: number; landKept: boolean; fw: number[]; elrsActive: boolean; rc: { throttle: number; yaw: number; pitch: number; roll: number } };

describe("Drone after an interruption in flight", () => {
  let link: SimTransport, d: Drone, draw: ReturnType<typeof setInterval> | undefined, ops: number[], stick = 0;
  const sim = () => link.drone as unknown as Peek;
  const drawing = (on: boolean) => {
    clearInterval(draw);
    if (on) draw = setInterval(() => { d.gate!.drawn(); d.setRc({ ...neutral(0), pitch: stick }); }, 16);
  };
  const rcAge = () => sim().t - sim().rcT;

  async function fly(model: SimModel) {
    link = new SimTransport(model);
    ops = [];
    const write = link.write.bind(link);
    link.write = (b) => { ops.push(b[0]); return write(b); };
    d = new Drone(new RcGate());
    stick = 0;
    drawing(true);
    await d.connect(link);
    await run(400);
    void d.arm(); await run(200);
    void d.takeoff(1.5); await run(5000);
    expect(sim().inAir).toBe(true);
    expect(sim().auto).toBe(AutoAction.NONE);
  }
  beforeEach(() => { vi.useFakeTimers(); });
  afterEach(async () => { drawing(false); await d.disconnect(); vi.useRealTimers(); });

  it("page stalled for 2 s: HOLD, HEARTBEAT but no RC, with the stick deflected and centred", async () => {
    await fly("indoor");
    sim().landKept = false;              // the HOLD of the short failsafe: firmware up to 0.19
    stick = 800;
    await run(200);
    drawing(false);
    await run(2000);
    drawing(true);
    await run(1500);
    expect(d.getSnapshot().lease.phase).toBe("waiting");
    expect(rcAge()).toBeGreaterThan(1.5);
    expect(sim().t - sim().lastAppMsg).toBeLessThan(0.4);
    expect(sim().auto).toBe(AutoAction.HOLD);
    stick = 0;
    await run(2000);
    expect(rcAge()).toBeGreaterThan(3);
    expect(sim().auto).toBe(AutoAction.HOLD);
  });

  it.each([false, true])("LAND of the failsafe after 3.5 s (F8 firmware: %s): goes on until SET_MODE, then RC", async (f8) => {
    await fly("indoor");
    sim().landKept = f8;
    if (!f8) sim().fw = [0, 19, 0];
    link.outage(3500);
    await run(4500);
    expect(d.getSnapshot().link).toBe("connected");
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(d.getSnapshot().lease.phase).toBe("waiting");
    ops = [];
    void d.resume();
    await run(100);
    expect(ops.filter((o) => o !== OP.RC && o !== OP.HEARTBEAT)).toEqual([OP.SET_MODE]);
    expect(ops.indexOf(OP.RC)).toBeGreaterThan(ops.indexOf(OP.SET_MODE));
    expect(sim().auto).toBe(AutoAction.NONE);
    expect(sim().mode).toBe(FlightMode.POS_HOLD);
    expect(rcAge()).toBeLessThan(0.1);
  });

  it("the first RC after Resume is neutral, whatever the input: a gamepad pushed after the tap waits for the centre", async () => {
    await fly("indoor");
    link.outage(1500);
    await run(3000);
    void d.resume();
    stick = 900;
    await run(400);
    expect(rcAge()).toBeLessThan(0.1);
    expect(sim().rc.pitch).toBe(0);
    stick = 0; await run(100);
    stick = 900; await run(100);
    expect(sim().rc.pitch).toBe(900);
  });

  // firmware up to 0.19 lands from 3 s, 0.20 from 1 s: the outage leaves the drone in the air when the pilot resumes
  it.each([[false, 3500], [true, 1500]])("a second failsafe after Resume still lands (F8 firmware: %s): SET_MODE has released the first one", async (f8, ms) => {
    await fly("indoor");
    sim().landKept = f8;
    if (!f8) sim().fw = [0, 19, 0];
    link.outage(ms);
    await run(ms + 1000);
    expect(sim().auto).toBe(AutoAction.LAND);
    void d.resume();
    await run(300);
    drawing(false);
    await run(3300);
    expect(sim().auto).toBe(AutoAction.LAND);
  });

  it("reconnected on the ground: nothing to take back", async () => {
    await fly("indoor");
    void d.land();
    await run(6000);
    expect(sim().inAir).toBe(false);
    link.outage(1000);
    await run(2500);
    expect(d.getSnapshot().lease.phase).toBe("held");
    expect(rcAge()).toBeLessThan(0.1);
  });

  it("landed during the interruption: said once; not after a KILL", async () => {
    await fly("indoor");
    const landed = vi.fn();
    d.onLanded(landed);
    drawing(false);
    await run(9000);
    drawing(true);
    await run(500);
    expect(landed).toHaveBeenCalledTimes(1);
    expect(d.getSnapshot().lease.phase).toBe("held");
  });
  it("KILL while waiting: works, and is not called a landing", async () => {
    await fly("indoor");
    const landed = vi.fn();
    d.onLanded(landed);
    link.outage(1500);
    await run(3000);
    expect(d.getSnapshot().lease.phase).toBe("waiting");
    d.kill();
    await run(2000);
    expect(sim().armed).toBe(false);
    expect(landed).not.toHaveBeenCalled();
  });

  it("app started again while the drone flies: no RC before Resume", async () => {
    await fly("indoor");
    const old = d;
    await old.disconnect();
    d = new Drone(new RcGate());
    drawing(true);
    await d.connect(link);
    await run(150);                                 // the first FLIGHT frame
    ops = [];
    await run(1500);
    expect(d.getSnapshot().lease.phase).toBe("waiting");
    expect(ops).not.toContain(OP.RC);
    expect(ops).toContain(OP.HEARTBEAT);
  });

  it("outdoors as before: RC is back at once after a reconnection", async () => {
    await fly("outdoor");
    link.outage(1500);
    await run(3000);
    expect(d.getSnapshot().lease.phase).toBe("held");
    expect(rcAge()).toBeLessThan(0.1);
  });

  it("ELRS radio in control: nothing to take back, no HOLD", async () => {
    await fly("indoor");
    sim().elrsActive = true;
    await run(300);
    ops = [];
    link.outage(1500);
    await run(3000);
    expect(d.getSnapshot().lease.phase).toBe("held");
    expect(ops).not.toContain(OP.HOLD);
  });
});
