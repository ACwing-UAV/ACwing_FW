// @vitest-environment happy-dom
/** The map of the cockpit is built on the ground or not at all: a page that stops for 200 ms sends no RC. The map library is replaced:
 *  WebGL is not here. */
import { readdirSync, readFileSync, statSync } from "node:fs";
import { join } from "node:path";
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

const made: { looks: number; host: HTMLElement }[] = [];
vi.mock("./mapView", () => ({
  MapView: class {
    looks = 0;
    constructor(public host: HTMLElement) { made.push(this); }
    look() { this.looks++; }
    update() {} setLook() {} resize() {} destroy() {}
  },
}));

let host: HTMLElement, root: Root;
let drone: typeof import("../link/drone").drone, link: import("../sim/simTransport").SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(300); };
type Sim = { armed: boolean; inAir: boolean; alt: number };
const button = () => host.querySelector<HTMLButtonElement>(".ck-map-btn");

async function start(model: "outdoor" | "indoor", o: { armed?: boolean; map?: boolean } = {}) {
  vi.resetModules();                      // the map lives as long as the page: a new one for each test
  const [{ App }, d, { SimTransport }, { appSettings }] = await Promise.all([import("../App"), import("../link/drone"), import("../sim/simTransport"), import("../settings/appSettings")]);
  drone = d.drone;
  appSettings.reset();
  appSettings.set({ lang: "en", map: o.map ?? true });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  link = new SimTransport(model);
  if (o.armed) arm();
  await act(async () => root.render(createElement(App)));
  await act(async () => { await drone.connect(link); });
  await run(2000);
}
const arm = () => Object.assign(link.drone as unknown as Sim, { armed: true, inAir: true, alt: 5 });
const disarm = () => Object.assign(link.drone as unknown as Sim, { armed: false, inAir: false, alt: 0 });

beforeEach(() => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  made.length = 0;
  location.hash = "";
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

describe("map of the cockpit", () => {
  it("is ready before the cockpit opens: outdoors the drone is armed from the connect page", async () => {
    await start("outdoor");
    expect(made).toHaveLength(1);
    arm();
    await open("#/cockpit");
    expect(made).toHaveLength(1);
    expect(button()).not.toBeNull();
  });
  it("app opened with the drone in flight: no map until the disarm", async () => {
    await start("outdoor", { armed: true });
    await open("#/cockpit");
    expect(made).toHaveLength(0);
    expect(button()).toBeNull();
    disarm();
    await run(1500);
    expect(made).toHaveLength(1);
    expect(button()).not.toBeNull();
  });
  it("works in flight only when it is shown, and survives a visit to another page", async () => {
    await start("outdoor");
    await open("#/cockpit");
    arm();
    await run(1000);
    const n = made[0].looks;
    await run(2000);
    expect(made[0].looks).toBe(n);
    await act(async () => button()!.click());
    await run(1000);
    expect(made[0].looks).toBeGreaterThan(n);
    expect(host.querySelector(".hud")).toBeNull();
    expect(host.querySelector(".cockpit")!.contains(made[0].host)).toBe(true);
    await open("#/settings/general");
    expect(host.contains(made[0].host)).toBe(true);
    await open("#/cockpit");
    expect(made).toHaveLength(1);
    expect(host.querySelector(".cockpit")!.contains(made[0].host)).toBe(true);
    expect(host.querySelector(".hud")).not.toBeNull();      // the cockpit opens with the horizon
  });
  it.each([["indoor", true], ["outdoor", false]] as const)("%s, setting %s: nothing is loaded", async (model, map) => {
    await start(model, { map });
    await open("#/cockpit");
    expect(made).toHaveLength(0);
    expect(button()).toBeNull();
  });
  it("the map page does not build a map with the motors armed", async () => {
    await start("outdoor", { armed: true });
    await open("#/map");
    expect(made).toHaveLength(0);
    disarm();
    await run(1500);
    expect(made.length).toBeGreaterThan(0);
  });
});

it("only mapView.ts loads the map library, and only with import(): the start of the app does not wait for it", () => {
  const files = (d: string): string[] => readdirSync(d).flatMap((f) => { const p = join(d, f); return statSync(p).isDirectory() ? files(p) : /\.tsx?$/.test(f) && !f.includes(".test.") ? [p] : []; });
  const bad = files("src").filter((f) => !f.endsWith("mapView.ts") && /^import (?!type).*("maplibre-gl"|\/mapView")/m.test(readFileSync(f, "utf8")));
  expect(bad).toEqual([]);
});
