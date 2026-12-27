// @vitest-environment happy-dom
/** Firmware up to 0.48 has no fence on the distance: no screen may promise one, on an outdoor drone either. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { CheckId } from "../protocol/ids";
import { checkValue } from "../screens/ConnectScreen";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });

beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  appSettings.reset();
  appSettings.set({ lang: "en" });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  link = new SimTransport("outdoor");
  link.drone.fw = [0, 48, 0];
  await act(async () => { await drone.connect(link); });
  await run(800);
  await send(drone.setParam("gfMaxAlt", 42), 200);
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

it("Settings: the height limits, no distance and no action", async () => {
  await open("#/settings/safety");
  expect(host.textContent).toContain("Max altitude");
  expect(host.textContent).not.toMatch(/geofence|Max distance|At the max distance/i);
});
it("cockpit and pre-flight check: the height limit in force, not the radius", async () => {
  await open("#/cockpit");
  expect(host.textContent).toContain("max altitude 42 m");
  expect(host.textContent).not.toMatch(/geofence|150 m/i);
  const c = drone.getSnapshot().checks!.items.find((i) => i.id === CheckId.FAILSAFE)!;
  expect(c.value).toBe(150);                                    // the drone sends the radius
  expect(checkValue(c, (k) => k, 4)).toBe("42 m");
});
it("the simulator flies past the radius, as the firmware", () => {
  const d = link.drone as unknown as { posN: number; failsafe: number; inAir: boolean; armed: boolean; alt: number; tick(dt: number): void };
  d.armed = d.inAir = true; d.alt = 5; d.posN = 400;
  for (let i = 0; i < 50; ++i) d.tick(0.02);
  expect(d.posN).toBeGreaterThan(399);
  expect(d.failsafe & 8).toBe(0);
});
