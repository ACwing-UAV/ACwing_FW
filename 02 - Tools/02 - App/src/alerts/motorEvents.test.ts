import { expect, it } from "vitest";
import { eventText } from "./alerts";
import { EventCode, PARAM_BY_KEY, SENSOR } from "../protocol/ids";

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
