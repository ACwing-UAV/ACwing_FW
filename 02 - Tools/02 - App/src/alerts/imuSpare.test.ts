import { expect, it } from "vitest";
import { eventText } from "./alerts";
import { CheckId, CheckState, EventCode } from "../protocol/ids";
import { checkValue } from "../screens/ConnectScreen";
import { translate } from "../i18n";

const LANGS = ["it", "en", "de", "es", "fr"] as const;

it("event IMU_SPARE: one text per case, in every language", () => {
  for (const l of LANGS) {
    const texts = [undefined, 1, 2, 3, 4].map((arg) => eventText({ code: EventCode.IMU_SPARE, text: "raw", arg }, l));
    expect(new Set(texts).size).toBe(5);
    expect(texts.some((x) => x === "raw" || x.includes("alerts."))).toBe(false);
  }
});

it("CHECKS item IMU: why, the worst first; a board with one IMU as before", () => {
  for (const l of LANGS) {
    const c = (value: number, state = CheckState.FAIL) => checkValue({ id: CheckId.IMU, state, value }, (k, v) => translate(l, k, v), 1);
    expect(new Set([c(1), c(2), c(4), c(0)]).size).toBe(4);
    expect(c(6)).toBe(c(4));
    expect(c(0)).toBe(translate(l, `checks.state.${CheckState.FAIL}`));
    expect(c(0, CheckState.OK)).toBe(translate(l, `checks.state.${CheckState.OK}`));
    expect(c(1)).not.toContain("checks.");
  }
});
