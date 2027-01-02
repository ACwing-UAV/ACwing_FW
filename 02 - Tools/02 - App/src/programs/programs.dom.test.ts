// @vitest-environment happy-dom
/** The page of the programs against the simulated drone: the steps before the flight, and everything that ends it. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { FlightGuard } from "../link/flightGuard";
import { ArmState, AutoAction, FF } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import { EMPTY, EXAMPLES, startWith } from "./examples";
import { flying } from "./guided";
import { programs } from "./store";

// Blockly measures its drawings: only a real browser can (tried with Playwright). Here the program comes from the store
vi.mock("./BlocksEditor", () => ({ BlocksEditor: () => null }));

let t0 = Date.now();
let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };
const button = (text: RegExp) => [...host.querySelectorAll("button")].find((b) => text.test(b.textContent ?? ""));
const press = async (b?: HTMLElement) => { await act(async () => { b!.click(); }); await run(300); };
const slide = async () => { await act(async () => { host.querySelector(".slide")!.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); }); await run(700); };
const flight = () => drone.getSnapshot().flight!;
const end = () => flying.get()?.getSnapshot().end;
const FAR = startWith({ type: "aw_takeoff", fields: { H: 1 } }, { type: "aw_move", fields: { DIR: "forward", M: 5 } }, { type: "aw_land" });

beforeEach(async () => {
  vi.useFakeTimers();
  vi.setSystemTime(t0 += 3_600_000);
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  localStorage.clear();
  programs.forget();
  appSettings.reset();
  appSettings.set({ lang: "en" });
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
const connect = async () => { link = new SimTransport("outdoor"); await act(async () => { await drone.connect(link); }); await run(3000); };
async function up(program = FAR) {
  await connect();
  programs.add("test", program);
  await open("#/programs/fly");
  await slide();
  expect(flight().arm).toBe(ArmState.ARMED);
  await press(button(/^Take off to 1 m$/));
  await run(5000);
  expect(host.textContent).toContain("Slide to start, radius");
}
async function start(program = FAR) { await up(program); await slide(); await run(800); expect(flight().auto).toBe(AutoAction.GUIDED); }

it("without a drone: the first example, its Python, the check, and no way to fly", async () => {
  await open("#/programs");
  expect(programs.get().list).toHaveLength(1);
  expect(host.textContent).toContain("drone.forward(1)");
  expect(host.textContent).toContain("10 orders");
  await press(button(/^Fly$/));
  await act(async () => { dispatchEvent(new Event("hashchange")); });      // happy-dom does not send it
  expect(host.textContent).toContain("Connect the drone over Bluetooth first");
  expect(host.querySelector(".slide")).toBeNull();
});

it("arming and taking off do not start the program", async () => {
  await up();
  await run(5000);
  expect(flying.get()).toBeNull();
  expect(flight().auto).toBe(AutoAction.NONE);
  expect(flight().flags & FF.IN_AIR).toBeTruthy();
});

it("flies to the end and lands", async () => {
  await up(EMPTY);
  await slide();
  await run(8000);
  expect(end()).toBe("done");
  expect(host.textContent).toContain("Program finished");
  expect(button(/^Fly again$/)).toBeDefined();
});

it("one tap stops it, and it starts again only from the slide", async () => {
  await start();
  expect(host.querySelectorAll(".kill")).toHaveLength(2);
  await press(button(/^Stop the program$/));
  await run(1000);
  expect(end()).toBe("user");
  expect(flight().auto).toBe(AutoAction.HOLD);
  expect(button(/^Stop the program$/)).toBeUndefined();
  await run(5000);
  expect(flight().auto).toBe(AutoAction.HOLD);
  await slide();
  expect(flight().auto).toBe(AutoAction.GUIDED);
});

it("Land lands it", async () => {
  await start();
  await press(button(/^Land$/));
  expect(end()).toBe("land");
  expect(flight().auto).toBe(AutoAction.LAND);
});

it("leaving the page stops it: the drone hovers", async () => {
  await start();
  await open("#/telemetry");
  await run(500);
  expect(flight().auto).toBe(AutoAction.HOLD);
  expect(flying.get()).toBeNull();
});

it("the app covered stops it", async () => {
  await start();
  const guard = new FlightGuard(drone);
  guard.change("inactive");
  await run(1000);
  expect(end()).toBe("other");
  expect(flight().auto).toBe(AutoAction.HOLD);
});

it("the motor stop ends it", async () => {
  await start();
  await act(async () => { drone.kill(); });
  await run(1000);
  expect(flight().arm).not.toBe(ArmState.ARMED);
  expect(end()).toBe("other");
});

it("a circle too small is not accepted", async () => {
  await up();
  const range = host.querySelector<HTMLInputElement>("input[type=range]")!;
  expect(range.value).toBe("6");
  await act(async () => { Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(range, "3"); range.dispatchEvent(new Event("input", { bubbles: true })); });
  expect(host.querySelector(".slide")!.getAttribute("aria-disabled")).toBe("true");
});

it("programs are kept on the device", () => {
  const a = programs.add("one", EXAMPLES.stairs);
  programs.add("two");
  programs.change(a.id, { name: "first" });
  programs.forget();
  expect(programs.get().list.map((x) => x.name)).toEqual(["two", "first"]);
  expect(programs.opened!.name).toBe("two");
  programs.remove(programs.opened!.id);
  expect(programs.opened!.name).toBe("first");
  localStorage.setItem("acwing.pilot.programs.v1", "{broken");
  programs.forget();
  expect(programs.get().list).toEqual([]);
});
