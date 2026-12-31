// @vitest-environment happy-dom
/** The real App on the simulator: from the connect page to the arming of an indoor drone, and the watch in flight. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import * as sound from "../alerts/beep";
import * as touch from "../input/haptics";
import { drone } from "../link/drone";
import { AutoAction } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import type { SimDrone, SimModel } from "../sim/simDrone";

let root: Root, host: HTMLElement, link: SimTransport, lock: "ok" | "refused";
/** the battery is one for the whole file: phoneBattery.ts asks for it once */
const phone = Object.assign(new EventTarget(), { level: 0.8, charging: false });
Object.assign(navigator, { getBattery: async () => phone });

const sim = () => link.drone as unknown as { armed: boolean; auto: number };
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const battery = (pct: number, charging = false) => act(async () => { Object.assign(phone, { level: pct / 100, charging }); phone.dispatchEvent(new Event("levelchange")); });
const text = () => host.textContent ?? "";
const q = (s: string) => host.querySelector<HTMLElement>(s);
const button = (s: string) => [...host.querySelectorAll("button")].find((b) => b.textContent === s);
const click = async (s: string) => { await act(async () => { button(s)!.click(); }); await run(600); };
const page = async (name: string) => {
  location.hash = `#/${name}`;
  await act(async () => { dispatchEvent(new Event("hashchange")); });
  await run(100);
};
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });
const fly = async () => { await page("cockpit"); await send(drone.arm(), 200); await send(drone.takeoff(1), 4000); };
/** no frame for ms, with the link up */
const quiet = async (ms: number) => { const d = link.drone, drain = d.drain; d.drain = () => []; await run(ms); d.drain = drain; };

async function open(model: SimModel, fw?: SimDrone["fw"]) {
  link = new SimTransport(model);
  if (fw) link.drone.fw = fw;
  await act(async () => { await drone.connect(link); });
  await run(300);
}
async function throughBrowser() {
  await page("preflight");
  await act(async () => { q(".pf-check input")!.click(); });
  await click("Continue in the browser");
}

beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  lock = "ok";
  const request = async () => { if (lock === "refused") throw new Error("no"); return Object.assign(new EventTarget(), { release: async () => undefined }); };
  Object.defineProperty(navigator, "wakeLock", { configurable: true, value: { request } });
  Object.assign(phone, { level: 0.8, charging: false });
  appSettings.reset();
  Object.assign(window, { innerWidth: 844, innerHeight: 390 });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  await battery(80);
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.restoreAllMocks();
  vi.useRealTimers();
});

describe("before arming, indoor drone, firmware 0.19", () => {
  beforeEach(() => open("indoor", [0, 19, 0]));

  it("the connect page leads to the pre-flight page and has no slide", async () => {
    await page("connect");
    expect(q('a[href="#/preflight"]')!.textContent).toBe("Continue to pre-flight");
    expect(q(".slide")).toBeNull();
  });

  it("in a browser the page asks first, and only the tick opens the way", async () => {
    await page("preflight");
    expect(text()).toContain("This is a browser tab, not the app");
    expect((button("Continue in the browser") as HTMLButtonElement).disabled).toBe(true);
    await act(async () => { q(".pf-check input")!.click(); });
    await click("Continue in the browser");
    expect(q(".pf-list")).not.toBeNull();
  });

  it("the slide is locked and says why; Set to land and 5 s of good link open it", async () => {
    await throughBrowser();
    expect(q(".slide.blocked")!.getAttribute("aria-disabled")).toBe("true");
    expect(q("#pf-todo")!.textContent).toContain("Set the drone to land when the link is lost.");
    await click("Set to land");
    expect([drone.param("fsAppShort"), drone.param("fsAppLong")]).toEqual([1, 1]);
    await run(6000);
    expect(q(".slide.blocked")).toBeNull();
    expect(text()).toContain("6 of 6 ready");
    await act(async () => { q(".slide .knob")!.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); });
    await run(600);
    expect(sim().armed).toBe(true);
    expect(location.hash).toBe("#/cockpit");
  });

  it("screen lock refused: no arming, until Try again works", async () => {
    lock = "refused";
    await throughBrowser();
    await click("Set to land");
    await run(6000);
    expect(q("#pf-todo")!.textContent).toBe("Switch off battery saver, then try again.");
    lock = "ok";
    await click("Try again");
    expect(q(".slide.blocked")).toBeNull();
  });

  it("phone battery: 15 % is accepted by the pilot, 9 % never", async () => {
    await throughBrowser();
    await click("Set to land");
    await battery(15);
    await run(6000);
    expect(q(".slide.blocked")).not.toBeNull();
    await click("Accept");
    expect(q(".slide.blocked")).toBeNull();
    await battery(9);
    expect(q(".slide.blocked")).not.toBeNull();
    expect(button("Accept")).toBeUndefined();
  });

  it("the cockpit has the same lock, with the way to the page", async () => {
    await page("cockpit");
    expect(q(".preflight-open")!.getAttribute("href")).toBe("#/preflight");
    expect(q(".preflight-open")!.textContent).toContain("Arming blocked");
    expect(q(".slide")).toBeNull();
  });

  it("the browser is asked about again after a disconnection", async () => {
    await throughBrowser();
    await act(async () => { await drone.disconnect(); });
    await run(200);
    expect(location.hash).toBe("#/connect");
    await open("indoor", [0, 19, 0]);
    await page("preflight");
    expect(text()).toContain("This is a browser tab, not the app");
  });
});

describe("before arming, indoor drone, firmware 0.20.0: it lands by itself", () => {
  beforeEach(() => open("indoor"));

  it("the failsafe is not asked for and not changed; 5 s of good link open the slide", async () => {
    await throughBrowser();
    expect(text()).not.toContain("If the link is lost");
    expect(button("Set to land")).toBeUndefined();
    expect(q(".slide.blocked")).not.toBeNull();
    await run(6000);
    expect(text()).toContain("5 of 5 ready");
    expect(q(".slide.blocked")).toBeNull();
    expect([drone.param("fsAppShort"), drone.param("fsAppLong")]).toEqual([0, 1]);     // 1: from the Mech B1 profile
  });

  it.each([["0.20.0", undefined, 2], ["0.19.0", [0, 19, 0] as SimDrone["fw"], 0]])("the settings say that both failsafes count outdoors only: firmware %s", async (_v, fw, n) => {
    if (fw) await open("indoor", fw);
    await page("settings/safety");
    expect(text()).toContain("App link lost for 1 s");
    expect(text().split("Outdoors only.").length - 1).toBe(n);
  });
});

it("outdoor drone: the slide on the connect page and in the cockpit as before, no pre-flight page", async () => {
  await open("outdoor");
  await page("connect");
  expect(q(".slide")).not.toBeNull();
  expect(q('a[href="#/preflight"]')).toBeNull();
  await page("cockpit");
  expect(q(".slide")).not.toBeNull();
  expect(q(".link-badge")).toBeNull();
  await page("preflight");
  expect(location.hash).toBe("#/connect");
});

describe("in flight, indoor drone", () => {
  beforeEach(async () => { await open("indoor"); await fly(); });

  it("phone battery at 5 %: LAND, once", async () => {
    const land = vi.spyOn(drone, "land");
    await battery(6);
    expect(land).not.toHaveBeenCalled();
    await battery(5);
    await run(200);
    expect(sim().auto).toBe(AutoAction.LAND);
    await battery(4);
    await run(200);
    expect(land).toHaveBeenCalledTimes(1);
  });

  it("not while it charges", async () => {
    const land = vi.spyOn(drone, "land");
    await battery(5, true);
    await run(200);
    expect(land).not.toHaveBeenCalled();
  });

  it("not while a KILL is under way", async () => {
    const land = vi.spyOn(drone, "land");
    link.drone.drain = () => [];                          // the KILL arrives, its ACK does not: still under way
    await act(async () => { drone.kill(); });
    expect(drone.getSnapshot().kill.phase).not.toBe("idle");
    await battery(5);
    await run(200);
    expect(land).not.toHaveBeenCalled();
    expect(sim().armed).toBe(false);
  });

  it("weak link: orange and what to do, no alarm. Bad link: red, one alarm", async () => {
    const beep = vi.spyOn(sound, "beep"), haptic = vi.spyOn(touch, "haptic");
    await run(5000);
    expect(q(".link-badge.good")).not.toBeNull();
    await quiet(350);
    await run(200);
    expect(q(".link-badge.weak")).not.toBeNull();
    expect(q(".link-frame")).toBeNull();
    expect(text()).toContain("Come closer.");
    expect(beep).not.toHaveBeenCalled();
    haptic.mockClear();
    await quiet(700);
    await run(1000);
    expect(q(".link-badge.bad")).not.toBeNull();
    expect(q(".link-frame")).not.toBeNull();
    expect(text()).toContain("Land now.");
    expect(beep).toHaveBeenCalledTimes(1);
    expect(haptic.mock.calls.filter(([k]) => k === "warn")).toHaveLength(1);
    expect(host.querySelectorAll("button.kill")).toHaveLength(2);
  });
});
