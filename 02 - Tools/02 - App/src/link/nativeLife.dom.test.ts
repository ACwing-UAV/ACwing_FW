// @vitest-environment happy-dom
/** The real App on the simulator inside a fake native shell: the App plugin as iOS and Android drive it. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Capacitor } from "@capacitor/core";
import { drone } from "./drone";
import { AutoAction, OP } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import type { SimModel } from "../sim/simDrone";
import { App } from "../App";

type Fn = (data?: unknown) => void;
const shell = vi.hoisted(() => ({ listeners: new Map<string, Set<(d?: unknown) => void>>(), minimized: 0 }));
vi.mock("@capacitor/app", () => ({
  App: {
    addListener: async (event: string, fn: Fn) => {
      const set = shell.listeners.get(event) ?? new Set();
      shell.listeners.set(event, set.add(fn));
      return { remove: async () => { set.delete(fn); } };
    },
    minimizeApp: async () => { shell.minimized++; },
  },
}));

type Peek = { armed: boolean; auto: number; landKept: boolean; elrsActive: boolean; rc: { pitch: number } };
type Platform = "ios" | "android";
let root: Root | null, host: HTMLElement, link: SimTransport, writes: { op: number; seq: number; at: number }[];
const sim = () => link.drone as unknown as Peek;
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });
const emit = (event: string, data?: unknown) => act(async () => { shell.listeners.get(event)?.forEach((l) => l(data)); });
const pointer = (el: Element, type: string, y: number) =>
  act(() => { el.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: 1, clientX: 0, clientY: y })); });
const ops = (op: number) => writes.filter((w) => w.op === op);
const orders = () => writes.map((w) => w.op).filter((op) => op !== OP.RC && op !== OP.HEARTBEAT);
const seqs = (op: number) => new Set(ops(op).map((w) => w.seq)).size;

/** what each system sends, in its order (AppPlugin.java with BridgeActivity.java, AppPlugin.swift) */
const system = {
  ios: { leave: () => emit("appStateChange", { isActive: false }), background: () => emit("pause"), back: () => emit("appStateChange", { isActive: true }) },
  android: { leave: () => emit("pause"), background: () => emit("appStateChange", { isActive: false }), back: () => emit("appStateChange", { isActive: true }) },
};

async function start(platform: Platform, model: SimModel) {
  vi.spyOn(Capacitor, "isNativePlatform").mockReturnValue(true);
  vi.spyOn(Capacitor, "getPlatform").mockReturnValue(platform);
  vi.spyOn(Capacitor, "isPluginAvailable").mockImplementation((name) => name === "App");
  root = createRoot(host);
  await act(async () => root!.render(createElement(App)));
  link = new SimTransport(model);
  const write = link.write.bind(link);
  link.write = (b) => { writes.push({ op: b[0], seq: b[1], at: Date.now() }); return write(b); };
  await act(async () => { await drone.connect(link); });
  await run(300);
  location.hash = "#/cockpit";
  await act(async () => { dispatchEvent(new Event("hashchange")); });
  await run(200);
  await send(drone.arm(), 200);
}
async function fly(platform: Platform, model: SimModel) {
  await start(platform, model);
  await send(drone.takeoff(1.5), 5000);
  writes = [];
}

beforeEach(() => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  shell.listeners.clear();
  shell.minimized = 0;
  writes = [];
  appSettings.reset();
  Object.assign(window, { innerWidth: 844, innerHeight: 390 });
  host = document.body.appendChild(document.createElement("div"));
});
afterEach(async () => {
  drone.mute(false);
  await act(async () => { root?.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.restoreAllMocks();
  vi.useRealTimers();
});

describe.each(["ios", "android"] as const)("%s, indoors", (platform) => {
  const os = system[platform];

  it("covered, still visible: HOLD at once and no LAND, with a stick deflected; it keeps hovering", async () => {
    await fly(platform, "indoor");
    const stick = host.querySelector(".stick-wrap.r .stick")!;
    await pointer(stick, "pointerdown", 0);
    await pointer(stick, "pointermove", -45);
    await run(200);
    writes = [];
    const t0 = Date.now();
    await os.leave();
    await run(3000);
    expect(ops(OP.HOLD)[0].at - t0).toBeLessThan(50);
    expect(seqs(OP.HOLD)).toBe(3);
    expect(new Set(orders())).toEqual(new Set([OP.HOLD]));
    expect(sim().auto).toBe(AutoAction.HOLD);
    expect(sim().rc.pitch).toBe(0);
  });

  it.each([5, 50, 200])("the background %i ms later: LAND, no HOLD after it, then silence", async (ms) => {
    await fly(platform, "indoor");
    sim().landKept = false;              // firmware up to 0.19: a HOLD would end the LAND
    await os.leave();
    await run(ms);
    writes = [];
    await os.background();
    await run(100);
    expect(orders()).toEqual([OP.LAND, OP.LAND, OP.LAND]);
    expect(seqs(OP.LAND)).toBe(1);
    expect(sim().auto).toBe(AutoAction.LAND);
    writes = [];
    await run(700);
    expect(writes).toEqual([]);
  });

  it("the orders of the first moment are lost: those of the background land the drone", async () => {
    await fly(platform, "indoor");
    const write = link.write;
    link.write = async () => undefined;
    await os.leave();
    await run(100);
    link.write = write;
    expect(sim().auto).toBe(AutoAction.NONE);
    await os.background();
    await run(100);
    expect(sim().auto).toBe(AutoAction.LAND);
  });

  it("back: the landing goes on without RC until Resume control", async () => {
    await fly(platform, "indoor");
    sim().landKept = true;
    await os.leave();
    await run(100);
    await os.background();
    await run(1500);
    await os.back();
    writes = [];
    await run(500);
    expect(sim().auto).toBe(AutoAction.LAND);
    expect(ops(OP.RC)).toEqual([]);
    await act(async () => [...host.querySelectorAll("button")].find((b) => b.textContent === "Resume control")!.click());
    await run(300);
    expect(sim().auto).toBe(AutoAction.NONE);
    expect(ops(OP.RC).length).toBeGreaterThan(0);
  });

  it("the focus alone is lost (notification shade): HOLD", async () => {
    await fly(platform, "indoor");
    await act(async () => { dispatchEvent(new Event("blur")); });
    await run(100);
    expect(orders()).toEqual([OP.HOLD, OP.HOLD, OP.HOLD]);
  });

  it("armed on the ground: DISARM", async () => {
    await start(platform, "indoor");
    expect(sim().armed).toBe(true);
    await os.leave();
    await run(200);
    expect(sim().armed).toBe(false);
  });

  it("nothing with the ELRS radio in control", async () => {
    await fly(platform, "indoor");
    sim().elrsActive = true;
    await run(300);
    writes = [];
    await os.leave();
    await os.background();
    await run(300);
    expect(orders()).toEqual([]);
  });
});

describe.each(["ios", "android"] as const)("%s, outdoors", (platform) => {
  it("HOLD at once and never LAND, although a finger still holds the stick; silence in the background", async () => {
    await fly(platform, "outdoor");
    const stick = host.querySelector(".stick-wrap.r .stick")!;
    await pointer(stick, "pointerdown", 0);
    await pointer(stick, "pointermove", -45);
    await run(200);
    expect(sim().rc.pitch).toBeGreaterThan(500);
    writes = [];
    await system[platform].leave();
    await run(1000);
    expect(new Set(orders())).toEqual(new Set([OP.HOLD]));
    expect(sim().auto).toBe(AutoAction.HOLD);
    expect(sim().rc.pitch).toBe(0);
    expect(writes.length).toBeGreaterThan(5);
    await system[platform].background();
    await run(100);
    writes = [];
    await run(500);
    expect(writes).toEqual([]);
  });
});

describe("Android back", () => {
  it("does nothing in flight", async () => {
    await fly("android", "indoor");
    const back = vi.spyOn(history, "back");
    await emit("backButton");
    expect(back).not.toHaveBeenCalled();
    expect(shell.minimized).toBe(0);
    expect(location.hash).toBe("#/cockpit");
  });

  it("disarmed: one page back; from the connect page to the background", async () => {
    await start("android", "indoor");
    await send(drone.disarm(), 300);
    const back = vi.spyOn(history, "back").mockImplementation(() => undefined);
    await emit("backButton");
    expect(back).toHaveBeenCalledTimes(1);
    location.hash = "#/connect";
    await emit("backButton");
    expect(back).toHaveBeenCalledTimes(1);
    expect(shell.minimized).toBe(1);
  });

  it("is not touched on iOS", async () => {
    await start("ios", "indoor");
    expect(shell.listeners.has("backButton")).toBe(false);
  });
});

it("the listeners leave with the app", async () => {
  await start("android", "indoor");
  await act(async () => { root!.unmount(); root = null; });
  expect([...shell.listeners.values()].every((s) => s.size === 0)).toBe(true);
});
