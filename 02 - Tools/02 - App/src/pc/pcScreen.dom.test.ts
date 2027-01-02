// @vitest-environment happy-dom
/** The page Control from the PC against the simulated drone and a PC made here. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { flying } from "../programs/guided";
import { AutoAction } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import { Kind } from "./channel";
import { pcLink } from "./control";
import { CODE, FakePc } from "./fakePc";

const pc = new FakePc();
vi.mock("./socket", () => ({ canOpenSocket: () => true, openSocket: (...a: Parameters<FakePc["open"]>) => pc.open(...a) }));

let t0 = Date.now(), host: HTMLElement, root: Root;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(300); };
const button = (text: RegExp) => [...host.querySelectorAll("button")].find((b) => text.test(b.textContent ?? ""));
const press = async (b?: HTMLElement) => { await act(async () => { b!.click(); }); await run(300); };
const slide = async () => { await act(async () => { host.querySelector(".slide")!.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); }); await run(700); };
const write = async (i: number, v: string) => { const x = host.querySelectorAll("input")[i]; await act(async () => { Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(x, v); x.dispatchEvent(new Event("input", { bubbles: true })); }); };
const auto = () => drone.getSnapshot().flight!.auto;

beforeEach(async () => {
  vi.useFakeTimers();
  vi.setSystemTime(t0 += 3_600_000);
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  localStorage.clear();
  appSettings.reset();
  appSettings.set({ lang: "en" });
  pc.mute = false;
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  await act(async () => { await drone.connect(new SimTransport("outdoor")); });
  await run(3000);
  await open("#/programs/pc");
});
afterEach(async () => {
  await act(async () => { root.unmount(); pcLink.disconnect(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});
async function linked() {
  await press(button(/by hand/));
  await write(0, "192.168.1.7");
  await write(1, CODE.toLowerCase());
  await press(button(/^Connect the PC$/));
}
async function given() {
  await linked();
  await slide();
  await press(button(/^Take off to 1 m$/));
  await run(5000);
  pc.say(Kind.PROGRAMS, Uint8Array.of(1));
  await run(300);
  await slide();
  expect(auto()).toBe(AutoAction.GUIDED);
}

it("a code that is not one is not tried", async () => {
  await press(button(/by hand/));
  await write(0, "192.168.1.7");
  await write(1, "ABC");
  await press(button(/^Connect the PC$/));
  expect(host.textContent).toContain("the code has 16 letters");
  expect(pcLink.getSnapshot().phase).toBe("off");
});

it("without a program on the PC there is nothing to give control to", async () => {
  await linked();
  expect(host.textContent).toContain("LAB-07");
  await slide();
  await press(button(/^Take off to 1 m$/));
  await run(5000);
  expect(host.textContent).toContain("Start the program on LAB-07");
  expect(host.querySelector(".slide")!.getAttribute("aria-disabled")).toBe("true");
  await slide();
  expect(auto()).toBe(AutoAction.NONE);
});

it("an order on the page, and the pilot takes control back from the bar", async () => {
  await given();
  pc.move(1, 1, 1);
  await run(600);
  expect(host.querySelector(".prog-said")!.textContent).toContain("forward 1 m");
  await press(button(/^Take control from the PC$/));
  expect(auto()).toBe(AutoAction.HOLD);
  expect(host.querySelector(".pc-log .cut")!.textContent).toContain("forward 1 m");
  pc.move(2, 2, 1);
  await run(1000);
  expect(auto()).toBe(AutoAction.HOLD);
});

it("a silent PC: the drone hovers, and after the reconnection the pilot is asked again", async () => {
  await given();
  pc.mute = true;
  await run(4000);
  expect(host.textContent).toContain("The PC has not answered for 3 seconds");
  expect(auto()).toBe(AutoAction.HOLD);
  pc.mute = false;
  await press(button(/^Connect the PC again$/));
  expect(host.textContent).toContain("Slide: control to the PC");
  expect(auto()).toBe(AutoAction.HOLD);
});

it("leaving the page ends it", async () => {
  await given();
  await open("#/telemetry");
  await run(500);
  expect(auto()).toBe(AutoAction.HOLD);
  expect(flying.get()).toBeNull();
  pc.move(3, 3, 1);
  await run(1000);
  expect(auto()).toBe(AutoAction.HOLD);
});
