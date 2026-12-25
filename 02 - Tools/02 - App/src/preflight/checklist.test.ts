import { describe, expect, it } from "vitest";
import { CheckState } from "../protocol/ids";
import type { LinkReading } from "../link/linkQuality";
import { gapTone, missing, preflight, type ItemId, type PreflightInput } from "./checklist";

const reading = (gapMs: number, measuredMs = 5000): LinkReading => ({ grade: "good", gapMs, gradeGapMs: gapMs, measuredMs, gaps: [] });
const READY: PreflightInput = {
  battery: { pct: 80, charging: false }, screen: "on", landsAlone: false, fsShort: 1, fsLong: 1, native: true,
  checks: { ready: true, items: [] }, link: reading(100), linkUp: true, accepted: new Set(),
};
const open = (over: Partial<PreflightInput>) => missing(preflight({ ...READY, ...over })).map((i) => `${i.id}:${i.state}:${i.say}`);
const accepted = (...ids: ItemId[]) => new Set(ids);

describe("what is missing before arming indoors", () => {
  it("nothing", () => expect(open({})).toEqual([]));

  it.each<[string, Partial<PreflightInput>, string]>([
    ["battery 19 %", { battery: { pct: 19, charging: false } }, "battery:warn:batteryLow"],
    ["battery 10 %", { battery: { pct: 10, charging: false } }, "battery:warn:batteryLow"],
    ["battery 9 %", { battery: { pct: 9, charging: false } }, "battery:fail:batteryFail"],
    ["battery not known", { battery: null }, "battery:warn:batteryUnknown"],
    ["screen refused", { screen: "refused" }, "screen:fail:screenRefused"],
    ["screen not supported", { screen: "unsupported" }, "screen:fail:screenUnsupported"],
    ["screen without an answer", { screen: "asking" }, "screen:wait:screenWait"],
    ["short failsafe hover", { fsShort: 0 }, "failsafe:fail:failsafeShort"],
    ["long failsafe not land", { fsLong: 0 }, "failsafe:fail:failsafeLong"],
    ["failsafe not read", { fsShort: null }, "failsafe:wait:reading"],
    ["browser", { native: false }, "app:warn:appBrowser"],
    ["drone not ready", { checks: { ready: false, items: [{ id: 1, state: CheckState.FAIL, value: 0 }] } }, "drone:fail:droneFail"],
    ["no checks", { checks: null }, "drone:wait:reading"],
    ["link down", { linkUp: false }, "link:fail:linkDown"],
    ["gap of 0.26 s", { link: reading(260) }, "link:fail:linkGap"],
    ["link test running", { link: reading(100, 4900) }, "link:wait:linkRun"],
  ])("%s", (_n, over, want) => expect(open(over)).toEqual([want]));

  it("a warning can be accepted, a failure cannot", () => {
    expect(open({ battery: { pct: 15, charging: false }, native: false, accepted: accepted("battery", "app") })).toEqual([]);
    expect(open({ battery: { pct: 9, charging: false }, screen: "unsupported", fsShort: 0, link: reading(300), accepted: accepted("battery", "screen", "failsafe", "link") })).toHaveLength(4);
  });

  it.each([[0, 0], [1, 0], [null, null]])("a drone that lands by itself is not asked for its failsafe (%s, %s)", (fsShort, fsLong) => {
    expect(open({ landsAlone: true, fsShort, fsLong })).toEqual([]);
    expect(preflight({ ...READY, landsAlone: true }).map((i) => i.id)).toEqual(["battery", "screen", "dnd", "app", "drone", "link"]);
  });

  it("what only takes time comes last", () => {
    expect(open({ screen: "asking", link: reading(300) })).toEqual(["link:fail:linkGap", "screen:wait:screenWait"]);
  });

  it("red only for a gap that is bad in flight too", () => {
    expect([100, 250, 251, 500, 501].map(gapTone)).toEqual(["ok", "ok", "warn", "warn", "crit"]);
  });
});
