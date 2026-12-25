import { describe, expect, it } from "vitest";
import { landsAloneIndoors } from "./landsAlone";

describe("the drone lands by itself indoors", () => {
  it.each<[string, number[] | null | undefined, boolean]>([
    ["0.7.0", [0, 7, 0], false],
    ["0.19.0", [0, 19, 0], false],
    ["0.19.255", [0, 19, 255], false],
    ["0.20.0", [0, 20, 0], true],
    ["0.20.1", [0, 20, 1], true],
    ["0.21.0", [0, 21, 0], true],
    ["1.0.0", [1, 0, 0], true],
    ["not known (null)", null, false],
    ["not known (no CAPS)", undefined, false],
  ])("firmware %s", (_v, fw, want) => expect(landsAloneIndoors(fw)).toBe(want));
});
