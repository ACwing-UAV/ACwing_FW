import { describe, expect, it } from "vitest";
import { packFlightRecord, unpackFlightRecord } from "./flightRecord";
import { eventText } from "../alerts/alerts";
import { EventCode } from "../protocol/ids";

describe("flight record", () => {
  it("is what the firmware packs (test_vert.c: 1234 ms, 3 gaps, app link, 2 resets)", () => {
    const arg = 0x230304d2;
    expect(unpackFlightRecord(arg)).toEqual({ longestMs: 1234, gaps: 3, reason: 3, bridgeResets: 2 });
    expect(packFlightRecord(unpackFlightRecord(arg))).toBe(arg);
  });
  it("saturates and stays a positive i32", () => {
    const arg = packFlightRecord({ longestMs: 1e6, gaps: 999, reason: 7, bridgeResets: 12 });
    expect(arg).toBeGreaterThan(0);
    expect(unpackFlightRecord(arg)).toEqual({ longestMs: 65535, gaps: 255, reason: 7, bridgeResets: 7 });
  });
  it.each(["it", "en", "de", "fr", "es"] as const)("text in %s: every reason has its own", (lang) => {
    const texts = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10].map((reason) => eventText({ code: EventCode.FLIGHT_RECORD, text: "", arg: packFlightRecord({ longestMs: 1234, gaps: 3, reason, bridgeResets: 0 }) }, lang));
    expect(new Set(texts).size).toBe(11);
    for (const x of texts) { expect(x).toContain("1.23"); expect(x).not.toMatch(/alerts\.|events\.|[{}]/); }
  });
});
