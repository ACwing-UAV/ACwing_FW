import { expect, it } from "vitest";
import { ceilingShown } from "./indoorRules";

it.each([[true, 2.5, 30, 2.5], [true, 4, 3, 3], [false, 2.5, 30, 30]])("ceiling, indoor %s, gfCeiling %d, gfMaxAlt %d: %d", (indoor, c, max, m) => {
  expect(ceilingShown(indoor, c, max)).toBe(m);
});
