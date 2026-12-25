// @vitest-environment happy-dom
/** The real App on the simulator: the motor stop from the finger to the motors. */
import { act, createElement } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import { drone } from "../link/drone";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";
import type { SimModel } from "../sim/simDrone";

let root: Root, host: HTMLElement, link: SimTransport;
const armed = () => (link.drone as unknown as { armed: boolean }).armed;
const run = (ms: number) => act(() => vi.advanceTimersByTimeAsync(ms));
const viewport = (w: number, h: number) => act(() => { Object.assign(window, { innerWidth: w, innerHeight: h }); dispatchEvent(new Event("resize")); });
const pointer = (el: Element, type: string, x = 0, y = 0, id = 1) =>
  act(() => { el.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: id, clientX: x, clientY: y })); });
const kills = () => [...host.querySelectorAll<HTMLButtonElement>("button.kill")];
const text = () => host.textContent ?? "";
const byText = (s: string) => [...host.querySelectorAll("button")].find((b) => b.textContent === s);
const page = async (name: string) => {
  location.hash = `#/${name}`;
  await act(async () => { dispatchEvent(new Event("hashchange")); });
  await run(100);
};
const send = (p: Promise<unknown>, ms: number) => act(async () => { await Promise.all([p, vi.advanceTimersByTimeAsync(ms)]); });
const fly = async () => { await send(drone.arm(), 200); await send(drone.takeoff(1), 3000); };

async function open(model: SimModel) {
  link = new SimTransport(model);
  await act(async () => { await drone.connect(link); });
  await run(300);
  await page("cockpit");
}

beforeEach(async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  HTMLElement.prototype.setPointerCapture = () => undefined;
  appSettings.reset();
  host = document.body.appendChild(document.createElement("div"));
  root = createRoot(host);
  await viewport(844, 390);
  await act(async () => root.render(createElement(App)));
});
afterEach(async () => {
  await act(async () => { root.unmount(); await drone.disconnect(); });
  await run(100);
  host.remove();
  location.hash = "";
  vi.useRealTimers();
});

describe("indoor drone", () => {
  beforeEach(() => open("indoor"));

  it.each([0, 1])("button %i: 0.5 s of hold stops the motors in the air, without a question", async (i) => {
    await fly();
    expect(kills()).toHaveLength(2);
    await pointer(kills()[i], "pointerdown");
    await run(400);
    expect(armed()).toBe(true);
    expect(text()).toContain("Keep holding: the motors stop and the drone falls");
    await run(200);
    expect(armed()).toBe(false);
  });

  it.each([
    ["lifted", (b: Element) => pointer(b, "pointerup")],
    ["pointercancel", (b: Element) => pointer(b, "pointercancel")],
    ["slipped away", (b: Element) => pointer(b, "pointermove", 200, 0)],
    ["window without focus", () => act(async () => { dispatchEvent(new Event("blur")); })],
  ])("%s before the end: nothing happens", async (_name, lose) => {
    await fly();
    await pointer(kills()[0], "pointerdown");
    await run(300);
    await lose(kills()[0]);
    await run(2000);
    expect(armed()).toBe(true);
    expect(text()).not.toContain("Keep holding");
  });

  it("the thumb trembles within the margin, another finger is lifted: the hold goes on", async () => {
    await fly();
    await pointer(kills()[0], "pointerdown");
    await pointer(kills()[0], "pointermove", 10, -10);
    await pointer(kills()[0], "pointerdown", 0, 0, 2);
    await pointer(kills()[0], "pointerup", 0, 0, 2);
    await run(600);
    expect(armed()).toBe(false);
  });

  it("disarmed: in their place in the cockpit without action, on no other page", async () => {
    expect(kills().map((b) => b.disabled)).toEqual([true, true]);
    for (const p of ["telemetry", "settings", "help", "logs", "connect"]) {
      await page(p);
      expect(kills()).toHaveLength(0);
    }
  });

  it("in flight: two on every page, with the way back and Land; also with a dialog open", async () => {
    await fly();
    for (const p of ["telemetry", "settings", "settings/safety", "help", "logs", "connect", "calib/1"]) {
      await page(p);
      expect(kills(), p).toHaveLength(2);
      expect(byText("Back to cockpit"), p).toBeTruthy();
      expect(document.documentElement.dataset.bottom).toBe("bar");
    }
    await page("cockpit");
    expect(kills()).toHaveLength(2);
    expect(document.documentElement.dataset.bottom).toBe("sticks");
  });

  it("phone turned upright in flight: two buttons and Land on the 'turn the phone' page; they stop the motors", async () => {
    await fly();
    await viewport(390, 844);
    await run(100);
    expect(text()).toContain("Turn the phone back to steer");
    expect(byText("Continue")).toBeUndefined();
    expect(byText("Land")).toBeTruthy();
    await pointer(kills()[1], "pointerdown");
    await run(600);
    expect(armed()).toBe(false);
  });

  it("link down: it waits with a countdown, then it is the first thing the drone hears", async () => {
    await fly();
    link.outage(3000);
    await run(200);
    await pointer(kills()[0], "pointerdown");
    await run(600);
    expect(text()).toContain("Motor stop waiting for the link");
    expect(armed()).toBe(true);
    await run(3200);
    expect(armed()).toBe(false);
    expect(text()).not.toContain("Motor stop waiting");
  });

  it("Cancel stop: the drone flies on", async () => {
    await fly();
    link.outage(1500);
    await run(100);
    await pointer(kills()[0], "pointerdown");
    await run(600);
    await act(async () => byText("Cancel stop")!.click());
    await run(3000);
    expect(armed()).toBe(true);
  });

  it("the link does not come back: a message says that it was not sent", async () => {
    await fly();
    link.outage(60_000);
    await run(100);
    await pointer(kills()[0], "pointerdown");
    await run(10_800);
    expect(text()).toContain("Motor stop not sent: the link did not come back");
    expect(kills()).toHaveLength(0);
  });
});

describe("outdoor drone", () => {
  beforeEach(() => open("outdoor"));
  const hold = async (ms: number) => { await pointer(kills()[0], "pointerdown"); await run(ms); };

  it("2 s of hold, then a confirmation in the air, in the place of the actions and not in a dialog", async () => {
    await fly();
    await hold(1900);
    expect(byText("Stop motors")).toBeUndefined();
    await run(200);
    expect(armed()).toBe(true);
    expect(host.querySelector("[role=dialog]")).toBeNull();
    await act(async () => byText("Stop motors")!.click());
    await run(200);
    expect(armed()).toBe(false);
  });

  it("the rule follows the setting flightArea: a GPS drone set to indoor stops after 0.5 s", async () => {
    await send(drone.setParam("flightArea", 1), 200);
    await fly();
    await hold(600);
    expect(armed()).toBe(false);
  });

  it("not confirmed: the drone flies on", async () => {
    await fly();
    await hold(2100);
    await act(async () => byText("Cancel")!.click());
    await run(500);
    expect(armed()).toBe(true);
    expect(byText("Stop motors")).toBeUndefined();
  });

  it("without the setting, or on the ground: no confirmation", async () => {
    await send(drone.arm(), 200);
    await hold(2100);
    expect(armed()).toBe(false);
    await run(500);
    appSettings.set({ killConfirm: false });
    await fly();
    await hold(2100);
    expect(armed()).toBe(false);
  });
});
