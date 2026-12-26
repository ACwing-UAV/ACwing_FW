// @vitest-environment happy-dom
/** The app covered or left in flight: page events → what the simulated drone receives. The real App. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "./drone";
import { webLife, type AppState } from "./appLife";
import { FlightGuard, type GuardedDrone } from "./flightGuard";
import { AutoAction, OP } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import type { SimModel } from "../sim/simDrone";

type Peek = { t: number; rcT: number; lastAppMsg: number; armed: boolean; inAir: boolean; auto: number; elrsActive: boolean; landKept: boolean; gpsNav: boolean; fw: number[]; rc: { pitch: number; throttle: number } };
type Write = { op: number; seq: number; at: number };
let root: Root, host: HTMLElement, link: SimTransport, writes: Write[], visibility: "visible" | "hidden" = "visible";
const sim = () => link.drone as unknown as Peek;
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });
const fire = (target: EventTarget, type: string) => act(async () => { target.dispatchEvent(new Event(type)); });
const pointer = (el: Element, type: string, x = 0, y = 0) =>
  act(() => { el.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: 1, clientX: x, clientY: y })); });
const button = (s: string) => [...host.querySelectorAll("button")].find((b) => b.textContent === s);
const ops = (op: number) => writes.filter((w) => w.op === op);
const orders = () => writes.map((w) => w.op).filter((op) => op !== OP.RC && op !== OP.HEARTBEAT);

/** As the browser does it: the event, and no drawing while hidden. */
const queue: FrameRequestCallback[] = [];
let realRaf: typeof requestAnimationFrame;
async function hide() {
  visibility = "hidden";
  vi.stubGlobal("requestAnimationFrame", (f: FrameRequestCallback) => { queue.push(f); return 0; });
  await fire(document, "visibilitychange");
}
async function show() {
  visibility = "visible";
  vi.stubGlobal("requestAnimationFrame", realRaf);
  for (const f of queue.splice(0)) realRaf(f);
  await fire(document, "visibilitychange");
}
async function connect(model: SimModel) {
  link = new SimTransport(model);
  const write = link.write.bind(link);
  link.write = (b) => { writes.push({ op: b[0], seq: b[1], at: Date.now() }); return write(b); };
  await act(async () => { await drone.connect(link); });
  await run(300);
  location.hash = "#/cockpit";
  await fire(window, "hashchange");
  await run(200);
}
async function fly(model: SimModel) {
  await connect(model);
  await send(drone.arm(), 200);
  await send(drone.takeoff(1.5), 5000);
  writes = [];
}
beforeEach(async () => {
  vi.useFakeTimers();
  realRaf = globalThis.requestAnimationFrame;
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  Object.defineProperty(document, "visibilityState", { configurable: true, get: () => visibility });
  visibility = "visible";
  writes = [];
  appSettings.reset();
  Object.assign(window, { innerWidth: 844, innerHeight: 390 });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
});
afterEach(async () => {
  drone.mute(false);
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  queue.length = 0;
  location.hash = "";
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

describe("background in the air, indoors", () => {
  it("LAND at once, three times with one seq, neutral sticks, then silence", async () => {
    await fly("indoor");
    const stick = host.querySelector(".stick-wrap.r .stick")!;
    await pointer(stick, "pointerdown");
    await pointer(stick, "pointermove", 0, -45);
    await run(200);
    expect(sim().rc.pitch).toBeGreaterThan(500);
    writes = [];
    const t0 = Date.now();
    await hide();
    await run(300);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(sim().rc.pitch).toBe(0);
    expect(ops(OP.LAND).map((w) => w.at - t0)).toEqual([0, 40, 80]);
    expect(new Set(ops(OP.LAND).map((w) => w.seq)).size).toBe(1);
    expect(orders()).toEqual([OP.LAND, OP.LAND, OP.LAND]);
    expect(writes.at(-1)!.at - t0).toBeLessThanOrEqual(80);
    writes = [];
    await run(1500);
    expect(writes).toEqual([]);
  });

  it("firmware 0.20.0: LAND goes on through 1 s and 3 s of silence with fsAppShort = hover, and HOLD does not end it", async () => {
    await fly("indoor");
    await hide();
    for (let i = 0; i < 7; i++) { await run(500); expect(sim().auto).toBe(AutoAction.LAND); }
    await show();
    await run(300);
    await send(drone.hold().catch(() => undefined), 200);
    expect(sim().auto).toBe(AutoAction.LAND);
  });

  it("firmware 0.19, fsAppShort = hover: the short failsafe turns the LAND into a HOLD after 1 s, the long one lands", async () => {
    await fly("indoor");
    sim().fw = [0, 19, 0];
    await hide();
    await run(900);
    expect(sim().auto).toBe(AutoAction.LAND);
    await run(600);
    expect(sim().auto).toBe(AutoAction.HOLD);
    await run(2000);
    expect(sim().auto).toBe(AutoAction.LAND);
  });

  it("firmware 0.22 outdoors: the failsafe hover does not replace a LAND that runs", async () => {
    await fly("outdoor");
    await send(drone.land(), 200);
    await hide();
    for (let i = 0; i < 4; i++) { await run(900); expect(sim().auto).toBe(AutoAction.LAND); }
  });

  it.each(["F8", "fsAppShort = land"])("%s, back after 2 s: the landing goes on, no RC; Resume gives control back", async (how) => {
    await fly("indoor");
    if (how === "F8") sim().landKept = true;
    else await send(drone.setParam("fsAppShort", 1), 200);
    writes = [];
    await hide();
    await run(2000);
    writes = [];
    await show();
    await run(1000);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(ops(OP.RC)).toEqual([]);
    expect(ops(OP.HEARTBEAT).length).toBeGreaterThan(3);
    expect(host.textContent).toContain("The drone is landing by itself");
    expect(host.textContent).toContain("The app was covered for 2 s.");
    await act(async () => button("Resume control")!.click());
    await run(300);
    expect(sim().auto).toBe(AutoAction.NONE);
    expect(sim().t - sim().rcT).toBeLessThan(0.1);
  });

  it("all three LAND lost: silence is the back-up, the drone lands by its failsafe", async () => {
    await fly("indoor");
    const write = link.write;
    link.write = async () => undefined;
    await hide();
    await run(100);
    link.write = write;
    await run(3200);
    expect(sim().auto).toBe(AutoAction.LAND);
  });

  it.each([["pagehide", () => window], ["pause", () => document]] as const)("%s does the same, and only once with visibilitychange", async (type, target) => {
    await fly("indoor");
    await fire(target(), type);
    await hide();
    await fire(window, "blur");
    await run(300);
    expect(orders()).toEqual([OP.LAND, OP.LAND, OP.LAND]);
  });

  it("inactive, then background, then back through inactive (iOS): HOLD, LAND, and no HOLD over the landing", async () => {
    await fly("indoor");
    sim().landKept = true;
    await fire(window, "blur");
    await hide();
    await run(2000);
    await fire(window, "blur");
    await show();
    await fire(window, "focus");
    await run(1500);
    expect(orders().slice(0, 4)).toEqual([OP.HOLD, OP.LAND, OP.LAND, OP.LAND]);
    expect(ops(OP.HOLD)).toHaveLength(1);
    expect(sim().auto).toBe(AutoAction.LAND);
  });
});

describe("inactive in the air, indoors", () => {
  it("neutral and HOLD although the stick was deflected; HEARTBEAT goes on; Resume when back", async () => {
    await fly("indoor");
    const stick = host.querySelector(".stick-wrap.r .stick")!;
    await pointer(stick, "pointerdown");
    await pointer(stick, "pointermove", 0, -45);
    await run(200);
    await fire(window, "blur");
    await run(1000);
    expect(sim().auto).toBe(AutoAction.HOLD);
    expect(sim().rc.pitch).toBe(0);
    expect(sim().t - sim().rcT).toBeGreaterThan(0.8);
    expect(sim().t - sim().lastAppMsg).toBeLessThan(0.4);
    await fire(window, "focus");
    await run(200);
    expect(host.textContent).toContain("The drone is hovering");
    expect(host.textContent).toContain("The app was covered for 1 s.");
    expect(button("Resume control")!.disabled).toBe(true);     // the finger never left the stick
    await pointer(stick, "pointerup");
    expect(button("Resume control")!.disabled).toBe(false);
  });

  it("during a landing: no HOLD", async () => {
    await fly("indoor");
    await send(drone.land(), 200);
    await fire(window, "blur");
    await run(1000);
    expect(ops(OP.HOLD)).toEqual([]);
    expect(sim().auto).toBe(AutoAction.LAND);
  });
});

describe("armed on the ground, indoors", () => {
  it.each([["background", hide], ["inactive", () => fire(window, "blur")]] as const)("%s: DISARM", async (_name, go) => {
    await connect("indoor");
    await send(drone.arm(), 300);
    await go();
    await run(100);
    expect(sim().armed).toBe(false);
  });

  it("a take-off that the last FLIGHT frame did not show yet: it lands", async () => {
    await connect("indoor");
    await send(drone.arm(), 300);
    await act(async () => { void drone.takeoff(1.5).catch(() => undefined); await vi.advanceTimersByTimeAsync(18); });
    await hide();
    expect(sim().inAir).toBe(true);
    await run(2000);
    expect(sim().inAir).toBe(false);
  });

  it("disarmed: nothing is sent", async () => {
    await connect("indoor");
    writes = [];
    await hide();
    await run(500);
    expect(orders()).toEqual([]);
  });
});

describe("outdoors: hover at once", () => {
  const cases = [["background", hide], ["inactive", () => fire(window, "blur")]] as const;
  const pushStick = async () => {
    const stick = host.querySelector(".stick-wrap.r .stick")!;
    await pointer(stick, "pointerdown");
    await pointer(stick, "pointermove", 0, -45);
    await run(200);
    expect(sim().rc.pitch).toBeGreaterThan(500);
    writes = [];
  };

  it.each(cases)("%s with a stick moved: neutral, then HOLD, and the drone hovers", async (_name, go) => {
    await fly("outdoor");
    await pushStick();
    await go();
    await run(100);
    expect(writes[0].op).toBe(OP.RC);
    expect(orders()).toEqual([OP.HOLD, OP.HOLD, OP.HOLD]);
    expect(new Set(ops(OP.HOLD).map((w) => w.seq)).size).toBe(3);
    await run(400);
    expect(sim().rc.pitch).toBe(0);
    expect(sim().auto).toBe(AutoAction.HOLD);
  });

  it("a HOLD that overtakes the neutral RC is cancelled by the drone: the next one holds", async () => {
    await fly("outdoor");
    await pushStick();
    const write = link.write;
    let late: Uint8Array | null = null;                      // the first neutral RC arrives after the first HOLD
    link.write = async (b) => {
      if (b[0] === OP.RC && !late) { late = b; return; }
      await write(b);
      if (b[0] === OP.HOLD && ops(OP.HOLD).length === 1) { sim().auto = AutoAction.NONE; await write(late!); }
    };
    await hide();
    await run(300);
    expect(sim().auto).toBe(AutoAction.HOLD);
  });

  it("background: silence after the HOLD, then the failsafe set in the drone", async () => {
    await fly("outdoor");
    await hide();
    await run(200);
    writes = [];
    await run(2000);
    expect(writes).toEqual([]);
    expect(sim().auto).toBe(AutoAction.HOLD);
    await run(3200);
    expect(sim().auto).not.toBe(AutoAction.HOLD);            // fsAppLong after fsHoverTime
    expect(sim().auto).not.toBe(AutoAction.NONE);
  });

  it("covered and back: it hovers until a stick moves, no button to press", async () => {
    await fly("outdoor");
    await fire(window, "blur");
    await run(1500);
    await fire(window, "focus");
    await run(500);
    expect(sim().auto).toBe(AutoAction.HOLD);
    expect(button("Resume control")).toBeUndefined();
    await pushStick();
    expect(sim().auto).toBe(AutoAction.NONE);
  });

  it.each(cases)("%s during an RTH: it goes on", async (_name, go) => {
    await fly("outdoor");
    sim().gpsNav = true;                                          // the firmware to come: today RTH is refused
    await send(drone.rth(), 300);
    writes = [];
    await go();
    await run(300);
    expect(orders()).toEqual([]);
    expect(sim().auto).toBe(AutoAction.RTH);
  });

  it.each(cases)("%s on the ground, armed: no order", async (_name, go) => {
    await connect("outdoor");
    await send(drone.arm(), 200);
    writes = [];
    await go();
    await run(500);
    expect(orders()).toEqual([]);
  });
});

describe.each(["indoor", "outdoor"] as const)("%s: covered for longer than fsHoverTime", (model) => {
  it("hovers, then lands", async () => {
    await fly(model);
    await send(drone.setParam("fsHoverTime", 8), 200);
    writes = [];
    await fire(window, "blur");
    await run(7800);
    expect(sim().auto).toBe(AutoAction.HOLD);
    await run(400);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(orders()).toEqual([OP.HOLD, OP.HOLD, OP.HOLD, OP.LAND, OP.LAND, OP.LAND].slice(3 - ops(OP.HOLD).length));
    expect(new Set(ops(OP.LAND).map((w) => w.seq)).size).toBe(1);
  });

  it("back in time: no LAND", async () => {
    await fly(model);
    writes = [];
    await fire(window, "blur");
    await run(4500);
    await fire(window, "focus");
    await run(3000);
    expect(ops(OP.LAND)).toEqual([]);
  });

  it("killed or already landed meanwhile: no LAND", async () => {
    await fly(model);
    writes = [];
    await fire(window, "blur");
    await run(1000);
    sim().armed = false;
    await run(6000);
    expect(ops(OP.LAND)).toEqual([]);
  });
});

describe("not its business", () => {

  it.each([["background", hide], ["inactive", () => fire(window, "blur")]] as const)("ELRS radio in control, %s: no order", async (_name, go) => {
    await fly("indoor");
    sim().elrsActive = true;
    await run(300);
    await go();
    await run(1500);
    expect(orders()).toEqual([]);
    expect(sim().auto).toBe(AutoAction.NONE);
  });

  it("a KILL under way: it goes on in the background, nothing between its frames", async () => {
    await fly("indoor");
    link.write = async (b) => { writes.push({ op: b[0], seq: b[1], at: Date.now() }); };    // no answer
    await act(async () => drone.kill());
    await run(80);
    await hide();
    writes = [];
    await run(1000);
    expect(new Set(orders())).toEqual(new Set([OP.KILL]));
    expect(ops(OP.KILL).length).toBeGreaterThan(20);
  });

  it("a KILL pressed between two LAND: the LAND stops", async () => {
    await fly("indoor");
    link.write = async (b) => { writes.push({ op: b[0], seq: b[1], at: Date.now() }); };
    await hide();
    await run(20);
    await act(async () => drone.kill());
    await run(300);
    expect(ops(OP.LAND)).toHaveLength(1);
    expect(ops(OP.KILL).length).toBeGreaterThan(5);
  });
});

describe("FlightGuard and webLife", () => {
  it("back within the three LAND: not muted afterwards", async () => {
    const mute = vi.fn();
    const f = { ...drone.getSnapshot().flight, arm: 1, flags: 1, input: 1, auto: 0 } as never;
    const port: GuardedDrone = { view: () => ({ flight: f, indoor: true, killing: false }), takeAway: vi.fn(), awayFor: vi.fn(), hoverTimeS: 5, holdOnce: vi.fn(), order: () => () => undefined, mute };
    const g = new FlightGuard(port);
    g.change("background");
    await run(30);
    g.change("active");
    await run(200);
    expect(mute.mock.calls).toEqual([[false]]);
  });

  it("webLife tells what the page events mean, and stops when asked", async () => {
    const told: AppState[] = [];
    const stop = webLife((s) => told.push(s));
    await fire(window, "blur");
    await fire(window, "focus");
    await hide();
    await fire(window, "focus");                              // still hidden
    await show();
    await fire(window, "pagehide");
    await fire(window, "pageshow");
    stop();
    await fire(window, "blur");
    expect(told).toEqual(["inactive", "active", "background", "active", "background", "active"]);
  });
});
