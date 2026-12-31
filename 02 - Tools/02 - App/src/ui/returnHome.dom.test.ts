// @vitest-environment happy-dom
/** Return to home and largest distance (link/goesHome.ts): offered with firmware 0.49 and a GPS. An older one lands where it is,
 *  so no screen may offer a return. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { OP } from "../protocol/ids";
import { appSettings, type AppSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

let host: HTMLElement, root: Root, link: SimTransport;
const run = (ms: number) => act(async () => { await vi.advanceTimersByTimeAsync(ms); });
const open = async (hash: string) => { location.hash = hash; await act(async () => { dispatchEvent(new Event("hashchange")); }); await run(200); };

async function connect(model: "outdoor" | "indoor", fw: [number, number, number]) {
  link = new SimTransport(model);
  link.drone.fw = fw;
  await act(async () => { await drone.connect(link); });
  await run(800);
}
/** Mech B1, the frame of the outdoor model, lands when the link is lost: set it to return */
async function toReturn() {
  for (const k of ["fsRadio", "fsAppLong"]) { await act(async () => { void drone.setParam(k, 2); }); await run(300); }
}
beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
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

const size = (width: number, height: number) => (window as unknown as { happyDOM: { setViewport(v: { width: number; height: number }): void } }).happyDOM.setViewport({ width, height });
const RTH = /RTH|[Rr]eturn(ing)? (to )?home|[Rr]itorn\w* a casa|Rückkehr|[Vv]olver a casa|[Rr]etour au point/;

const names = () => [...host.querySelectorAll("button")].map((b) => `${b.textContent} ${b.getAttribute("aria-label")}`).join("|");
async function pressH() {
  await open("#/cockpit");
  const ops: number[] = [], write = link.write.bind(link);
  link.write = ((...a: Parameters<typeof write>) => { ops.push(a[0][0]); return write(...a); }) as typeof link.write;
  await act(async () => { window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyH", key: "h" })); });
  await run(200);
  expect(ops.length).toBeGreaterThan(0);
  return ops;
}

describe("firmware 0.48", () => {
beforeEach(() => connect("outdoor", [0, 48, 0]));
it.each(["en", "it", "de", "es", "fr"] as AppSettings["lang"][])("no screen speaks of a return, %s", async (lang) => {
  await act(async () => { appSettings.set({ lang }); });
  for (const h of ["#/", "#/cockpit", "#/telemetry", "#/help", "#/settings/general", "#/settings/controls", "#/settings/safety", "#/settings/hardware"]) {
    await open(h);
    const labels = [...host.querySelectorAll("[aria-label],[title]")].map((e) => `${e.getAttribute("aria-label")} ${e.getAttribute("title")}`).join(" ");
    expect(`${h} ${(host.textContent ?? "").replace(/firmware \S+/g, "")} ${labels}`).not.toMatch(RTH);
  }
});
it.each([[1280, 800], [844, 390], [390, 844]])("cockpit in flight, %i x %i: land and hover, no return", async (w, h) => {
  size(w, h);
  await open("#/cockpit");
  const d = link.drone as unknown as { armed: boolean; inAir: boolean; alt: number };
  d.armed = d.inAir = true; d.alt = 5;
  await run(600);
  expect(names()).toMatch(/\bland\b/i);
  expect(names()).not.toMatch(RTH);
});
it("a failsafe set to RTH in the drone shows what it does: land", async () => {
  await toReturn();
  expect(drone.param("fsRadio")).toBe(2);
  expect(drone.param("fsAppLong")).toBe(2);
  await open("#/settings/safety");
  const names = [...host.querySelectorAll("select")].map((e) => e.selectedOptions[0]?.textContent);
  expect(names.filter((n) => n === "Land").length).toBeGreaterThanOrEqual(2);
  expect(names).not.toContain("");
});
it("the H key sends nothing", async () => {
  expect(await pressH()).not.toContain(OP.RTH);
});
});

it("0.49.0 has no choice for the critical battery", async () => {
  await connect("outdoor", [0, 49, 0]);
  await open("#/settings/safety");
  expect(host.querySelector("#p-rthAlt, #p-fsAppLong")).not.toBeNull();
  expect(host.querySelector("#p-battCritAct")).toBeNull();
});

describe("firmware 0.49, GPS", () => {
  beforeEach(() => connect("outdoor", [0, 49, 1]));
  it("Settings: distance, action, height of the return, and RTH as a failsafe", async () => {
    await toReturn();
    await open("#/settings/safety");
    expect(host.textContent).toMatch(/Flight limits.*Max distance from home.*At the max distance.*RTH altitude/);
    const chosen = [...host.querySelectorAll("select")].map((e) => e.selectedOptions[0]?.textContent);
    expect(chosen.filter((n) => n === "Return to home").length).toBe(2);
    expect(host.querySelector<HTMLSelectElement>("#p-battCritAct")?.selectedOptions[0]?.textContent).toBe("Land");
  });
  it.each([[1280, 800], [844, 390]])("cockpit in flight, %i x %i: a button, and the H key", async (w, h) => {
    size(w, h);
    await open("#/cockpit");
    const d = link.drone as unknown as { armed: boolean; inAir: boolean; alt: number };
    d.armed = d.inAir = true; d.alt = 5;
    await run(600);
    expect(names()).toMatch(RTH);
    if (w > 1000) expect(host.textContent).toContain("distance 150 m");
    expect(await pressH()).toContain(OP.RTH);
  });
});
it("indoor drone: no return", async () => {
  await connect("indoor", [0, 49, 0]);
  await open("#/settings/safety");
  expect(host.textContent).not.toMatch(/Max distance|At the max distance|RTH/);
  expect(await pressH()).not.toContain(OP.RTH);
});
