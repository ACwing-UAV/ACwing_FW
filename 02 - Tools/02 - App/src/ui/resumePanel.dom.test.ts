// @vitest-environment happy-dom
/** The real App on the simulator: the cockpit without control, and "Resume control". */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { AutoAction, FlightMode } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import type { SimDrone, SimModel } from "../sim/simDrone";

type Peek = { t: number; rcT: number; armed: boolean; inAir: boolean; auto: number; mode: number; landKept: boolean; fw: [number, number, number]; posN: number; rc: { throttle: number; pitch: number; roll: number } };
let root: Root, host: HTMLElement, link: SimTransport;
const sim = () => link.drone as unknown as Peek;
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const viewport = (w: number, h: number) => act(() => { Object.assign(window, { innerWidth: w, innerHeight: h }); dispatchEvent(new Event("resize")); });
const pointer = (el: Element, type: string, x = 0, y = 0, id = 1) =>
  act(() => { el.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: id, clientX: x, clientY: y })); });
const stick = (side: "l" | "r") => host.querySelector(`.stick-wrap.${side} .stick`)!;
const button = (s: string) => [...host.querySelectorAll("button")].find((b) => b.textContent === s);
const text = () => host.textContent ?? "";
const click = (b: HTMLButtonElement) => act(async () => { b.click(); });
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });
const outage = async (ms: number, thenRun: number) => { await act(async () => link.outage(ms)); await run(thenRun); };

async function fly(model: SimModel, w = 844, h = 390, fw?: SimDrone["fw"]) {
  await viewport(w, h);
  link = new SimTransport(model);
  if (fw) link.drone.fw = fw;
  await act(async () => { await drone.connect(link); });
  await run(300);
  location.hash = "#/cockpit";
  await act(async () => { dispatchEvent(new Event("hashchange")); });
  await run(200);
  await send(drone.arm(), 200);
  await send(drone.takeoff(1.5), 5000);
}
beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  appSettings.reset();
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

describe.each([["phone", 844, 390], ["tablet", 1180, 820]] as const)("%s, indoor drone", (_name, w, h) => {
  beforeEach(() => fly("indoor", w, h));

  it("link closed: sticks locked, the plan of the drone, the age of the data, both KILL buttons", async () => {
    await outage(60_000, 2300);
    expect(text()).toContain("Link lost. Reconnecting");
    expect(text()).toContain("After 1 s without link the drone lands by itself, and it goes on landing when the link is back.");
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(text()).toContain("Data 2 s old");
    expect(host.querySelectorAll(".stick.locked")).toHaveLength(2);
    expect(button("Resume control")).toBeUndefined();
    expect(host.querySelectorAll("button.kill:not(.idle)")).toHaveLength(2);
  });

  it("back while it lands: says so by its own report; Resume gives the sticks back", async () => {
    await outage(3500, 4600);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(text()).toContain("The drone is landing by itself");
    expect(text()).toContain("The link was lost for 4 s.");
    const b = button("Resume control")!;
    expect(b.disabled).toBe(false);
    await click(b);
    await run(300);
    expect(sim().auto).toBe(AutoAction.NONE);
    expect(button("Resume control")).toBeUndefined();
    expect(host.querySelector(".stick.locked")).toBeNull();
    await pointer(stick("r"), "pointerdown");
    await pointer(stick("r"), "pointermove", 0, -45);
    await run(100);
    expect(sim().rc.pitch).toBeGreaterThan(500);
  });

  it("back after a short loss: it hovers and goes on hovering", async () => {
    sim().landKept = false;                // firmware up to 0.19; from 0.20 it lands
    await outage(1200, 4000);
    expect(sim().auto).toBe(AutoAction.HOLD);
    expect(text()).toContain("The drone is hovering");
    expect(button("Resume control")!.disabled).toBe(false);
  });
});

describe("link closed, firmware 0.19, indoor drone: the plan is that of the parameters", () => {
  beforeEach(() => fly("indoor", 844, 390, [0, 19, 0]));

  it.each([[0, 1, "hovers after 1 s and lands after 3 s", AutoAction.HOLD], [0, 0, "the drone hovers after 1 s.", AutoAction.HOLD], [1, 1, "the drone lands by itself. The", AutoAction.LAND]])("fsAppShort %i, fsAppLong %i", async (short, long, says, auto) => {
    await send(drone.setParam("fsAppShort", short), 200);
    // 0 = hover without end: only firmware up to 0.21 has it
    const d = link.drone as unknown as { params: Map<number, number>; emitParam(id: number): void };
    d.params.set(11, long);
    d.emitParam(11);
    await run(200);
    await outage(60_000, 2300);
    expect(text()).toContain(says);
    expect(text()).not.toContain("goes on landing");
    expect(sim().auto).toBe(auto);
  });
});

describe("link closed, outdoors, firmware 0.22", () => {
  it.each([[48, AutoAction.LAND], [49, AutoAction.RTH]])("fsHoverTime ends the hover, 40 m from home, firmware 0.%d", async (minor, end) => {
    await fly("outdoor");
    sim().fw = [0, minor, 0];
    sim().posN = 40;
    await send(drone.setParam("fsAppLong", 2), 200);          // Mech B1 lands from the factory
    await send(drone.setParam("fsHoverTime", 4), 200);
    expect(drone.hoverTimeS).toBe(4);
    await outage(60_000, 3500);
    expect(sim().auto).toBe(AutoAction.HOLD);
    await run(1000);      // the simulator stops when the app gives up after 5 s
    expect(sim().auto).toBe(end);
  });

  it("without GPS: LAND", async () => {
    await fly("indoor");
    await send(drone.setParam("flightArea", 2), 200);
    (link.drone as unknown as { areaIndoor: boolean }).areaIndoor = false;      // as if armed with it
    await send(drone.setParam("fsHoverTime", 3), 200);
    await outage(60_000, 2300);
    expect(sim().auto).toBe(AutoAction.HOLD);
    await run(1500);
    expect(sim().auto).toBe(AutoAction.LAND);
  });
});

describe("phone, indoor drone", () => {
  beforeEach(() => fly("indoor"));

  it("a finger on a stick: locked, not moved, and Resume waits until it lets go", async () => {
    await pointer(stick("r"), "pointerdown");
    await pointer(stick("r"), "pointermove", 45, -45);
    await outage(1200, 3000);
    expect(button("Resume control")!.disabled).toBe(true);
    await pointer(stick("r"), "pointermove", 45, 45);
    await pointer(stick("r"), "pointerup");
    expect(button("Resume control")!.disabled).toBe(false);
    await pointer(stick("l"), "pointerdown", 0, 0, 2);
    expect(button("Resume control")!.disabled).toBe(true);
    await pointer(stick("l"), "pointercancel", 0, 0, 2);
    await click(button("Resume control")!);
    await run(300);
    expect(sim().rc).toMatchObject({ throttle: 0, pitch: 0, roll: 0 });
    expect(sim().t - sim().rcT).toBeLessThan(0.2);
  });

  it("the keys do not give control back: Space and the arrows leave the landing alone", async () => {
    await outage(3500, 4600);
    for (const code of ["Space", "ArrowUp"]) await act(async () => { dispatchEvent(new KeyboardEvent("keydown", { code })); });
    await run(300);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(sim().t - sim().rcT).toBeGreaterThan(3);
    expect(button("Resume control")!.disabled).toBe(true);        // an arrow is held: not at rest
    await act(async () => { dispatchEvent(new KeyboardEvent("keyup", { code: "ArrowUp" })); });
    await run(100);
    expect(button("Resume control")!.disabled).toBe(false);
  });

  it("the mode buttons end a landing too: not offered before Resume", async () => {
    await outage(3500, 4600);
    await click(host.querySelector<HTMLButtonElement>(".chip.mode")!);
    const modes = [...host.querySelectorAll<HTMLButtonElement>(".ck-modepick button")];
    expect(modes).toHaveLength(4);
    expect(modes.every((b) => b.disabled)).toBe(true);
    expect(sim().mode).toBe(FlightMode.POS_HOLD);
  });

  it("landed before Resume: no banner, and it says that it has landed", async () => {
    await outage(3500, 4000);
    for (let i = 0; i < 100 && sim().inAir; i++) await run(100);
    await run(200);
    expect(sim().inAir).toBe(false);
    expect(text()).toContain("The drone has landed");
    expect(button("Resume control")).toBeUndefined();
    expect(host.querySelector(".lease-banner")).toBeNull();
  });

  it("the drone refuses (battery): still no control, and the reason is said", async () => {
    await outage(1200, 3000);
    (link.drone as unknown as { battLock: boolean }).battLock = true;
    await click(button("Resume control")!);
    await run(300);
    expect(button("Resume control")).toBeDefined();
    expect(text()).toMatch(/[Bb]attery/);
    expect(host.querySelectorAll(".stick.locked")).toHaveLength(2);
  });
});

it("outdoor drone: the cockpit as before, sticks free after a reconnection", async () => {
  await fly("outdoor");
  await outage(1200, 1000);
  expect(host.querySelector(".stick.locked")).toBeNull();
  expect(text()).toContain("reconnecting");
  await run(2000);
  expect(button("Resume control")).toBeUndefined();
  expect(sim().t - sim().rcT).toBeLessThan(0.2);
});
