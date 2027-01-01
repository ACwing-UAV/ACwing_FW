// @vitest-environment happy-dom
/** "Find the drone" (command FIND, firmware 0.56): where it is offered, what it sends, when it goes away. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { AckResult, PARAM_BY_KEY, Reason } from "../protocol/ids";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };
const button = (text: RegExp) => [...host.querySelectorAll("button")].find((b) => text.test(b.textContent ?? ""));
const press = async (b?: HTMLElement) => { await act(async () => { b!.click(); }); await run(300); };
const playing = () => { const d = link.drone as unknown as { findUntil: number; t: number }; return d.findUntil > d.t; };

beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  appSettings.reset();
  appSettings.set({ lang: "en" });
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  link = new SimTransport("outdoor");
  await act(async () => { await drone.connect(link); });
  await run(800);
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

it.each(["#/map", "#/settings/general"])("%s: plays, counts down, stops", async (page) => {
  await open(page);
  await press(button(/^Play$/));
  expect(playing()).toBe(true);
  await run(10000);
  expect(button(/^Stop \((49|50) s\)$/)).toBeTruthy();
  await press(button(/^Stop/));
  expect(playing()).toBe(false);
  expect(button(/^Play$/)).toBeTruthy();
});

it("ends by itself after a minute, and with a KILL", async () => {
  await open("#/map");
  await press(button(/^Play$/));
  await run(60000);
  expect(button(/^Play$/)).toBeTruthy();
  expect(playing()).toBe(false);
  await press(button(/^Play$/));
  await act(async () => { drone.kill(); });
  await run(300);
  expect(playing()).toBe(false);
  expect(drone.getSnapshot().findUntil).toBeNull();
});

it("not offered by a firmware that does not know it, nor with the motors armed", async () => {
  await open("#/map");
  (link.drone as unknown as { armed: boolean }).armed = true;
  await run(500);
  expect(button(/^Play$/)).toBeUndefined();
  await expect(Promise.all([expect(drone.find(60)).rejects.toMatchObject({ result: AckResult.REJECTED, reason: Reason.ARMED }), run(200)])).resolves.toBeTruthy();
  (link.drone as unknown as { armed: boolean }).armed = false;
  await run(500);
  expect(button(/^Play$/)).toBeTruthy();
  const { [PARAM_BY_KEY.motorTones.id]: _, ...older } = drone.getSnapshot().params;
  drone.getSnapshot().params = older;
  await run(1000);
  expect(drone.canFind).toBe(false);
  expect(button(/^Play$/)).toBeUndefined();
});
