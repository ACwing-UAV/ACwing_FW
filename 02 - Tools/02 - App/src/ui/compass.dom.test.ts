// @vitest-environment happy-dom
/** Two compasses (firmware >= 0.38, ADR 0019): what the pilot reads when one stops or when they disagree. */
import { act, createElement } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";
import { App } from "../App";
import { eventText } from "../alerts/alerts";
import { drone } from "../link/drone";
import { CheckId, CheckState, EventCode } from "../protocol/ids";
import { checkValue } from "../screens/ConnectScreen";
import { appSettings } from "../settings/appSettings";
import { SimTransport } from "../sim/simTransport";

const LANG_CODES = ["it", "en", "de", "es", "fr"] as const;

it("event COMPASS: one text per case, in every language", () => {
  for (const l of LANG_CODES) {
    const texts = [1, 2, 3].map((arg) => eventText({ code: EventCode.COMPASS, text: "raw", arg }, l));
    expect(new Set(texts).size).toBe(3);
    expect(texts.some((x) => x === "raw" || x.startsWith("alerts."))).toBe(false);
  }
  expect(eventText({ code: EventCode.COMPASS, text: "raw", arg: 9 }, "en")).toBe("Compass in use changed");
});

it("event GPS_LOST: a wrong heading has its own text (firmware >= 0.48)", () => {
  for (const l of LANG_CODES) {
    const [fix, heading] = [0, 1].map((arg) => eventText({ code: EventCode.GPS_LOST, text: "raw", arg }, l));
    expect(heading).not.toBe(fix);
    expect([fix, heading].some((x) => x === "raw" || x.startsWith("alerts."))).toBe(false);
  }
});

it("CHECKS: interference in the low byte, the reason above it", () => {
  const t = (k: string, v?: Record<string, string | number>) => (v ? `${k}:${v.i}` : k);
  const c = (value: number) => checkValue({ id: CheckId.COMPASS, state: CheckState.WARN, value }, t, 1);
  expect(c(18)).toBe("calib.compass.interference:18");
  expect(c(0x100 | 5)).toBe("calib.compass.interference:5 · checks.compassDiffer");
  expect(c(0x200 | 5)).toBe("checks.compassLost");
  expect(c(0x300 | 5)).toBe("checks.compassLost");
});

it("CHECKS: link quality in the low byte, a radio without a KILL switch above it (firmware >= 0.51)", () => {
  const c = (state: CheckState, value: number) => checkValue({ id: CheckId.RADIO, state, value }, (k: string) => k, 1);
  expect(c(CheckState.OK, 100)).toBe("LQ 100%");
  expect(c(CheckState.WARN, 0x100 | 90)).toBe("LQ 90% · checks.noKillSw");
  expect(c(CheckState.WARN, 0x100)).toBe("LQ 0% · checks.noKillSw");
  expect(c(CheckState.NA, 0)).toBe("common.na");
});

it("pre-flight list: calibration offered only when it helps", async () => {
  vi.useFakeTimers();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  appSettings.reset();
  appSettings.set({ lang: "en" });
  const host = document.body.appendChild(document.createElement("div"));
  const root = createRoot(host);
  await act(async () => root.render(createElement(App)));
  const link = new SimTransport("outdoor");
  await act(async () => { await drone.connect(link); });
  const show = async (state: CheckState, value: number) => {
    const real = drone.getSnapshot();
    vi.spyOn(drone, "getSnapshot").mockReturnValue({ ...real, checks: { ...real.checks!, items: [{ id: CheckId.COMPASS, state, value }] } });
    location.hash = "#/connect";
    await act(async () => { root.render(createElement(App, { key: value })); dispatchEvent(new Event("hashchange")); });
    const li = [...host.querySelectorAll(".checklist li")].find((x) => x.textContent!.includes("Compass"))!;
    return [li.textContent, !!li.querySelector("a")];
  };
  try {
    await act(async () => { await vi.advanceTimersByTimeAsync(1500); });
    expect(await show(CheckState.OK, 4)).toEqual(["CompassInterference 4%", false]);
    expect(await show(CheckState.WARN, 18)).toEqual(["CompassCalibrate", true]);
    expect(await show(CheckState.WARN, 0x104)).toEqual(["CompassInterference 4% · the two compasses disagreeCalibrate", true]);
    expect(await show(CheckState.WARN, 0x204)).toEqual(["Compassno data", false]);
  } finally {
    vi.restoreAllMocks();
    await act(async () => { root.unmount(); });
    vi.useRealTimers();
  }
});
