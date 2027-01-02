// @vitest-environment happy-dom
/** The page of the tuning stand against the simulated drone: when it starts, what stops it, what it shows. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { FlightGuard } from "../link/flightGuard";
import { ArmState, EventCode, OP } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

let t0 = Date.now();
let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };
const button = (text: RegExp) => [...host.querySelectorAll("button")].find((b) => text.test(b.textContent ?? ""));
const press = async (b?: HTMLElement) => { await act(async () => { b!.click(); }); await run(300); };
const slide = () => host.querySelector<HTMLElement>(".slide");
const tickAll = async () => { for (const c of host.querySelectorAll<HTMLInputElement>("label.choice input")) if (!c.checked) await act(async () => { c.click(); }); };
const begin = async () => {
  await tickAll();
  await act(async () => { slide()!.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); });
  await run(600);
};
const armed = () => drone.getSnapshot().flight?.arm === ArmState.ARMED;
const ended = (code: number) => drone.getSnapshot().events.filter((e) => e.code === code && e.at > t0);

beforeEach(async () => {
  vi.useFakeTimers();
  vi.setSystemTime(t0 += 3_600_000);            // the events of the test before are still in the list: older
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  appSettings.reset();
  appSettings.set({ lang: "en" });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  link = new SimTransport("outdoor");
  await act(async () => { await drone.connect(link); });
  await run(3000);
  await open("#/stand");
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

it("starts only with every point ticked, and asks again when the axis changes", async () => {
  expect(slide()!.getAttribute("aria-disabled")).toBe("true");
  await tickAll();
  expect(slide()!.getAttribute("aria-disabled")).toBe("false");
  await press(button(/^Pitch$/));
  expect(slide()!.getAttribute("aria-disabled")).toBe("true");
});

it("runs to the end and shows the result", async () => {
  await press(button(/^Pitch$/));
  await begin();
  expect(armed()).toBe(true);
  expect(host.textContent).toContain("Test running");
  expect(slide()).toBeNull();
  expect(host.querySelectorAll(".kill")).toHaveLength(2);
  expect(button(/^Land/)).toBeUndefined();
  await run(15000);
  expect(armed()).toBe(false);
  expect(host.querySelector(".stand-table tbody")!.textContent).toContain("Pitch1,65130.0");
  expect(host.textContent).toContain("Pitch: test 1 of 3. Repeat it.");
  await press(button(/^Start again$/));
  expect(host.querySelector(".stand-table")).toBeNull();
});

it("one tap stops it", async () => {
  await begin();
  await press(button(/^Stop the test$/));
  expect(armed()).toBe(false);
  expect(ended(EventCode.STAND_GAIN)).toHaveLength(0);
});

it("leaving the page stops it", async () => {
  await begin();
  expect(armed()).toBe(true);
  await open("#/telemetry");
  await run(300);
  expect(armed()).toBe(false);
});

it("leaving the page before the drone has answered stops it too", async () => {
  await tickAll();
  await act(async () => { slide()!.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); });
  await open("#/telemetry");
  await run(2500);
  expect(armed()).toBe(false);
});

it.each(["inactive", "background"] as const)("outdoors too, the app %s disarms", async (life) => {
  await begin();
  const guard = new FlightGuard(drone);
  await act(async () => { guard.change(life); });
  await run(200);
  expect(armed()).toBe(false);
  await act(async () => { guard.change("active"); });
});

it("a stop of the drone stays on the page with its reason", async () => {
  await begin();
  await act(async () => { drone.sendRaw((s) => Uint8Array.of(OP.HOLD, s)); });
  await run(300);
  expect(armed()).toBe(false);
  expect(host.querySelector('.content [role="alert"]')!.textContent).toBe("Stand test stopped: another command");
});

it("not offered by an older firmware, nor over the cable", async () => {
  await open("#/settings/calibration");
  expect(host.querySelector('a[href="#/stand"]')).toBeTruthy();
  link.drone.fw = [0, 56, 0];
  await act(async () => { drone.sendRaw((s) => Uint8Array.of(OP.REQUEST, s, 0x05)); });
  await run(300);
  const caps = drone.getSnapshot().caps!;
  if (caps.fw[1] !== 56) throw new Error("CAPS not read again");
  expect(host.querySelector('a[href="#/stand"]')).toBeNull();
  await open("#/stand");
  await tickAll();
  expect(slide()!.getAttribute("aria-disabled")).toBe("true");
});
