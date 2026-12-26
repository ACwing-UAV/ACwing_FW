// @vitest-environment happy-dom
/** No firmware flies home by GPS yet (RTH_FLOWN, HANDOVER_FW §7.4): the drone lands where it is. No screen may offer a return,
 *  on an outdoor drone either. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { OP, RTH_FLOWN } from "../protocol/ids";
import { appSettings, type AppSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };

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

const RTH = /RTH|[Rr]eturn(ing)? (to )?home|[Rr]itorn\w* a casa|Rückkehr|[Vv]olver a casa|[Rr]etour au point/;

it("a drone with GPS, and the constant still false", () => {
  expect(drone.hasGps).toBe(true);
  expect(RTH_FLOWN).toBe(false);
});
it.each(["en", "it", "de", "es", "fr"] as AppSettings["lang"][])("no screen speaks of a return, %s", async (lang) => {
  await act(async () => { appSettings.set({ lang }); });
  for (const h of ["#/", "#/cockpit", "#/telemetry", "#/help", "#/settings/general", "#/settings/controls", "#/settings/safety", "#/settings/hardware"]) {
    await open(h);
    const labels = [...host.querySelectorAll("[aria-label],[title]")].map((e) => `${e.getAttribute("aria-label")} ${e.getAttribute("title")}`).join(" ");
    expect(`${h} ${(host.textContent ?? "").replace(/firmware \S+/g, "")} ${labels}`).not.toMatch(RTH);
  }
});
it.each([[1280, 800], [844, 390], [390, 844]])("cockpit in flight, %i x %i: land and hover, no return", async (w, h) => {
  (window as unknown as { happyDOM: { setViewport(v: { width: number; height: number }): void } }).happyDOM.setViewport({ width: w, height: h });
  await open("#/cockpit");
  const d = link.drone as unknown as { armed: boolean; inAir: boolean; alt: number };
  d.armed = d.inAir = true; d.alt = 5;
  await run(600);
  const names = [...host.querySelectorAll("button")].map((b) => `${b.textContent} ${b.getAttribute("aria-label")}`).join("|");
  expect(names).toMatch(/\bland\b/i);
  expect(names).not.toMatch(RTH);
});
it("a failsafe set to RTH in the drone shows what it does: land", async () => {
  expect(drone.param("fsRadio")).toBe(2);
  expect(drone.param("fsAppLong")).toBe(2);
  await open("#/settings/safety");
  const names = [...host.querySelectorAll("select")].map((e) => e.selectedOptions[0]?.textContent);
  expect(names.filter((n) => n === "Land").length).toBeGreaterThanOrEqual(2);
  expect(names).not.toContain("");
});
it("the H key sends nothing", async () => {
  await open("#/cockpit");
  const ops: number[] = [], write = link.write.bind(link);
  link.write = ((...a: Parameters<typeof write>) => { ops.push(a[0][0]); return write(...a); }) as typeof link.write;
  await act(async () => { window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyH", key: "h" })); });
  await run(200);
  expect(ops.length).toBeGreaterThan(0);
  expect(ops).not.toContain(OP.RTH);
});
