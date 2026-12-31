// @vitest-environment happy-dom
/** The real App on the simulator, with a DOM: what the drone receives when the screen changes under the pilot's hands. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { ArmState, AutoAction, FlightMode } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import { HoldButton } from "../ui/kit";

type SimPeek = { t: number; rcT: number; lastAppMsg: number; armed: boolean; rc: { throttle: number; yaw: number; pitch: number; roll: number } };
const CENTRED = { throttle: 0, yaw: 0, pitch: 0, roll: 0 };

let root: Root, host: HTMLElement, link: SimTransport;
const sim = () => link.drone as unknown as SimPeek;
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const viewport = (w: number, h: number) => act(() => { Object.assign(window, { innerWidth: w, innerHeight: h }); dispatchEvent(new Event("resize")); });
const pointer = (el: Element, type: string, x = 0, y = 0, id = 1) =>
  act(() => { el.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: id, clientX: x, clientY: y })); });
const stick = (side: "l" | "r") => host.querySelector(`.stick-wrap.${side} .stick`)!;
/** right stick forward and right, held (the layout is 0 in happy-dom: the coordinates are offsets from the centre) */
const deflect = async () => {
  await pointer(stick("r"), "pointerdown");
  await pointer(stick("r"), "pointermove", 45, -45);
  await run(200);
  expect(sim().rc.pitch).toBeGreaterThan(500);
  expect(sim().rc.roll).toBeGreaterThan(500);
};
const stopDrawing = () => vi.stubGlobal("requestAnimationFrame", () => 0);

async function openCockpit() {
  link = new SimTransport("indoor");
  await act(async () => { await drone.connect(link); });
  await run(300);
  location.hash = "#/cockpit";
  await act(async () => { dispatchEvent(new Event("hashchange")); });
  await run(300);
}

beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  appSettings.reset();
  location.hash = "";
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await viewport(844, 390);
  await act(async () => root.render(createElement(App)));
  await openCockpit();
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);                                              // `drone` is shared: its queued notification runs before the clock is replaced
  host.remove();
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

describe("the cockpit is left in flight (another page, link up)", () => {
  type Air = { auto: AutoAction; alt: number; vz: number; inAir: boolean; fw: [number, number, number] };
  const air = () => link.drone as unknown as Air;
  const go = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); };
  const climbing = async () => {
    const send = (p: Promise<unknown>, ms: number) => Promise.all([p, run(ms)]);
    await send(drone.arm(), 200);
    await send(drone.takeoff(1.2), 5000);
    await send(drone.setMode(FlightMode.ANGLE), 200);
    await deflect();
    expect(air().inAir).toBe(true);
    expect(air().auto).toBe(AutoAction.NONE);
  };

  it("neutral sticks at once, hover, LAND after fsHoverTime", async () => {
    await climbing();
    await go("#/settings");
    await run(150);
    expect(sim().rc).toEqual(CENTRED);
    await run(700);
    expect(air().auto).toBe(AutoAction.HOLD);
    await run(3500);
    expect(air().auto).toBe(AutoAction.HOLD);
    await run(1500);
    expect(air().auto).toBe(AutoAction.LAND);
    await run(9000);
    expect(air().inAir).toBe(false);
  });

  it("back in the cockpit during the hover: the pilot flies again", async () => {
    await climbing();
    await go("#/settings");
    await run(1500);
    expect(air().auto).toBe(AutoAction.HOLD);
    await go("#/cockpit");
    await run(500);
    expect(air().auto).toBe(AutoAction.NONE);
    await run(8000);
    expect(air().inAir).toBe(true);
  });

  it("firmware before 0.28.0: the app orders the HOLD", async () => {
    await climbing();
    air().fw = [0, 27, 0];
    drone.getSnapshot().caps!.fw = [0, 27, 0];
    await go("#/settings");
    await run(300);
    expect(air().auto).toBe(AutoAction.HOLD);
  });
});

describe("no RC keeps an old deflection", () => {
  it("D1: phone turned to portrait with a stick deflected: neutral, also back in landscape", async () => {
    await deflect();
    await viewport(390, 844);
    await run(300);
    expect(host.querySelector(".stick")).toBeNull();
    expect(sim().t - sim().rcT).toBeLessThan(0.2);            // the page draws: RC flows, centred
    expect(sim().rc).toEqual(CENTRED);
    await viewport(844, 390);
    await run(300);
    expect(sim().rc).toEqual(CENTRED);
  });

  it("D2: the page stops drawing: RC and HEARTBEAT stop, the drone sees the silence", async () => {
    await deflect();
    stopDrawing();
    await run(3000);
    expect(sim().t - sim().rcT).toBeGreaterThan(2.5);
    expect(sim().t - sim().lastAppMsg).toBeGreaterThan(2.5);
  });

  it("D2: HEARTBEAT from Settings stops with the drawing too", async () => {
    location.hash = "#/settings";
    await act(async () => { dispatchEvent(new Event("hashchange")); });
    await run(2000);
    expect(sim().t - sim().lastAppMsg).toBeLessThan(0.4);     // drawn: the drone keeps its link
    stopDrawing();
    await run(3000);
    expect(sim().t - sim().lastAppMsg).toBeGreaterThan(2.5);
  });

  it.each([
    ["window blur", () => { dispatchEvent(new Event("blur")); }],
    ["orientation change", () => { dispatchEvent(new Event("orientationchange")); }],
    ["page hidden", () => { dispatchEvent(new Event("pagehide")); }],
    ["pointercancel", () => { stick("r").dispatchEvent(new PointerEvent("pointercancel", { bubbles: true, pointerId: 1 })); }],
    ["lost pointer capture", () => { stick("r").dispatchEvent(new PointerEvent("lostpointercapture", { bubbles: true, pointerId: 1 })); }],
  ])("%s: neutral, and the finger still on the glass does not take over again", async (_name, lose) => {
    await deflect();
    await act(async () => lose());
    await run(100);
    expect(sim().rc).toEqual(CENTRED);
    await pointer(stick("r"), "pointermove", 45, -45);
    await run(100);
    expect(sim().rc).toEqual(CENTRED);
    await deflect();                                            // pressed again: control as before
  });

  it("window blur while the page has just stopped drawing: neutral without another frame", async () => {
    await deflect();
    stopDrawing();
    await act(async () => { dispatchEvent(new Event("blur")); });
    await run(100);
    expect(sim().rc).toEqual(CENTRED);
  });

  it("keyboard and gamepad obey the same gate; after a long stall a deflected gamepad waits for the centre", async () => {
    const axes = [0, 0, 0.9, 0];
    vi.stubGlobal("navigator", Object.assign(Object.create(navigator), { getGamepads: () => [{ connected: true, id: "pad", axes }] }));
    await act(async () => { dispatchEvent(new KeyboardEvent("keydown", { code: "ArrowUp" })); });
    await run(200);
    expect(sim().rc.roll).toBeGreaterThan(500);
    expect(sim().rc.pitch).toBeGreaterThan(500);
    const queue: FrameRequestCallback[] = [];
    const raf = globalThis.requestAnimationFrame;
    vi.stubGlobal("requestAnimationFrame", (f: FrameRequestCallback) => { queue.push(f); return 0; });
    await run(2000);
    expect(sim().t - sim().rcT).toBeGreaterThan(1.5);
    vi.stubGlobal("requestAnimationFrame", raf);
    for (const next of queue) raf(next);
    await run(500);
    expect(sim().t - sim().rcT).toBeLessThan(0.2);
    expect(sim().rc).toEqual(CENTRED);
    expect(host.textContent).toContain("centre the sticks");
    axes[2] = 0;
    await act(async () => { dispatchEvent(new KeyboardEvent("keyup", { code: "ArrowUp" })); });
    await run(100);
    expect(host.textContent).not.toContain("centre the sticks");
    axes[2] = 0.9;
    await run(200);
    expect(sim().rc.roll).toBeGreaterThan(500);
  });

  it("ANGLE in the air: turning the phone and opening the cockpit again put the collective at the centre, never at the bottom", async () => {
    await act(async () => { await Promise.all([drone.arm(), vi.advanceTimersByTimeAsync(200)]); });
    await act(async () => { await Promise.all([drone.takeoff(1), vi.advanceTimersByTimeAsync(5000)]); });
    await act(async () => { await Promise.all([drone.setMode(FlightMode.ANGLE), vi.advanceTimersByTimeAsync(300)]); });
    await pointer(stick("l"), "pointerdown");
    await pointer(stick("l"), "pointermove", 0, -30);
    await pointer(stick("l"), "pointerup", 0, -30);
    await run(100);
    expect(sim().rc.throttle).toBeGreaterThan(300);             // the collective stays where the finger left it
    await viewport(390, 844);
    await run(100);
    expect(sim().rc).toEqual(CENTRED);
    await viewport(844, 390);
    for (const page of ["settings", "cockpit"]) {
      location.hash = `#/${page}`;
      await act(async () => { dispatchEvent(new Event("hashchange")); });
      await run(100);
    }
    expect(drone.getSnapshot().flight?.arm).toBe(ArmState.ARMED);
    expect(sim().rc.throttle).toBe(0);
  });
});

describe("the gamepad goes away (battery empty, Bluetooth lost, unplugged)", () => {
  type Air = { auto: AutoAction; alt: number; inAir: boolean };
  const air = () => link.drone as unknown as Air;
  const send = (p: Promise<unknown>, ms: number) => Promise.all([p, run(ms)]);
  let axes: number[] | null;
  beforeEach(() => {
    axes = [0, 0, 0, 0];
    vi.stubGlobal("navigator", Object.assign(Object.create(navigator), { getGamepads: () => (axes ? [{ connected: true, id: "pad", axes }] : []) }));
  });

  it("while it flies in ANGLE: neutral and hover, not the touch stick left at the bottom", async () => {
    await send(drone.setMode(FlightMode.ANGLE), 300);
    expect(sim().rc.throttle).toBe(-1000);                       // on the ground: the collective at the bottom
    await send(drone.arm(), 200);
    axes![1] = -0.3;
    await run(4000);
    expect(air().inAir).toBe(true);
    const h = air().alt;
    axes = null;
    const seen: number[] = [];
    for (let i = 0; i < 20; i++) { await run(20); seen.push(sim().rc.throttle); }
    expect(seen.filter((v) => v < 0)).toEqual([]);                 // not even for one frame
    expect(sim().rc.throttle).toBe(0);
    expect(air().auto).toBe(AutoAction.HOLD);
    expect(host.textContent).toContain("Gamepad lost");
    await run(4000);
    expect(air().auto).toBe(AutoAction.HOLD);
    expect(air().alt).toBeGreaterThan(h - 0.5);
    await deflect();                                              // the touch sticks take over
    expect(air().auto).toBe(AutoAction.NONE);
    await run(8000);                                              // the notice goes away
  });

  it("plugged in but not used: nothing changes for who flies with the touch sticks", async () => {
    await send(drone.arm(), 200);
    await send(drone.takeoff(1.2), 5000);
    await send(drone.setMode(FlightMode.ANGLE), 300);
    axes = null;
    await run(500);
    expect(air().auto).toBe(AutoAction.NONE);
    expect(host.textContent).not.toContain("Gamepad lost");
  });
});

describe("HoldButton (D8)", () => {
  let box: HTMLElement, r: Root, held: ReturnType<typeof vi.fn<() => void>>;
  const btn = () => box.querySelector("button")!;
  beforeEach(async () => {
    held = vi.fn<() => void>();
    box = document.body.appendChild(document.createElement("div"));
    r = createRoot(box);
    await act(async () => r.render(createElement(HoldButton, { ms: 800, onHold: held, children: "x" })));
  });
  afterEach(async () => { await act(async () => r.unmount()); box.remove(); });

  it("acts once after the whole hold", async () => {
    await pointer(btn(), "pointerdown");
    await run(700);
    expect(held).not.toHaveBeenCalled();
    await run(200);
    expect(held).toHaveBeenCalledTimes(1);
  });
  it("a button that left the screen does not act", async () => {
    await pointer(btn(), "pointerdown");
    await run(400);
    await act(async () => r.render(null));
    await run(2000);
    expect(held).not.toHaveBeenCalled();
  });
  it.each([
    ["window blur", () => { dispatchEvent(new Event("blur")); }],
    ["page hidden", () => { dispatchEvent(new Event("pagehide")); }],
    ["pointercancel", () => { btn().dispatchEvent(new PointerEvent("pointercancel", { bubbles: true })); }],
    ["lost pointer capture", () => { btn().dispatchEvent(new PointerEvent("lostpointercapture", { bubbles: true })); }],
    ["focus moved away", () => { btn().dispatchEvent(new FocusEvent("focusout", { bubbles: true })); }],
  ])("%s cancels the hold", async (_name, lose) => {
    await pointer(btn(), "pointerdown");
    await run(400);
    await act(async () => lose());
    await run(2000);
    expect(held).not.toHaveBeenCalled();
  });
  it("two fingers, both lifted: no forgotten timer acts", async () => {
    await pointer(btn(), "pointerdown", 0, 0, 1);
    await run(100);
    await pointer(btn(), "pointerdown", 0, 0, 2);
    await pointer(btn(), "pointerup", 0, 0, 1);
    await pointer(btn(), "pointerup", 0, 0, 2);
    await run(2000);
    expect(held).not.toHaveBeenCalled();
  });
});
