import { expect, it } from "vitest";
import { eventText } from "./alerts";
import { DisarmCause, EventCode, PARAM_BY_KEY, SENSOR } from "../protocol/ids";

it("a stopped motor and a hot ESC say which one, in every language", () => {
  for (const l of ["it", "en", "de", "es", "fr"] as const)
    for (const code of [EventCode.MOTOR_STOPPED, EventCode.MOTOR_HOT]) {
      const one = eventText({ code, text: "raw", arg: 3 }, l), none = eventText({ code, text: "raw" }, l);
      expect(one).toContain("3");
      expect(one).not.toContain("alerts.");
      expect(none).not.toBe("raw");
      expect(none).not.toContain("{n}");
    }
  expect(eventText({ code: EventCode.MOTOR_STOPPED, text: "raw", arg: 2 }, "it")).toBe("Il motore 2 non gira");
});

it("the magnets of the motors are a setting only with the telemetry of the ESCs", () => {
  expect(PARAM_BY_KEY.motorPoles).toMatchObject({ id: 120, def: 14, needs: SENSOR.ESC_TLM });
});

it("a motor lost in flight: what the drone does, in every language", () => {
  for (const l of ["it", "en", "de", "es", "fr"] as const) {
    const t = [undefined, 4, 4 + 256, 4 + 512, 4 + 256 + 512, 256 + 512].map((arg) => eventText({ code: EventCode.MOTOR_OUT, text: "raw", arg }, l));
    for (const x of t) { expect(x).not.toBe("raw"); expect(x).not.toMatch(/alerts\.|\{n\}/); }
    for (const x of t.slice(1, 5)) expect(x).toContain("4");
    expect(t[3]).toBe(t[4]);
    expect(new Set(t).size).toBe(5);
    expect(eventText({ code: EventCode.DISARMED, text: "raw", arg: DisarmCause.MOTOR }, l)).not.toBe(eventText({ code: EventCode.DISARMED, text: "raw" }, l));
  }
});
