/** Motor layouts, as control/motor_layout.c of the firmware (parameters `motorLayout`, `motorOut1..8`; CAPS.frame). */
import { FrameType } from "./ids";

export interface Motor {
  /** clockwise propeller, seen from above */
  cw: boolean;
  /** name of the place: calib.motors.pos.<pos>; "ring" = the arm number n clockwise from the nose */
  pos: string;
  arm: number;
  /** coaxial frames: above or below the arm */
  level?: "above" | "below";
  /** place in the drawing, 0..1 */
  x: number;
  y: number;
}

/** a motor alone on its arm; deg clockwise from the nose */
const single = (pos: string, deg: number, cw: boolean, arm = 0): Motor => {
  const a = (deg * Math.PI) / 180;
  return { pos, cw, arm, x: 0.5 + 0.37 * Math.sin(a), y: 0.5 - 0.38 * Math.cos(a) };
};
const quad: Motor[] = [
  { pos: "rr", cw: true, arm: 0, x: 0.72, y: 0.74 },
  { pos: "fr", cw: false, arm: 0, x: 0.72, y: 0.26 },
  { pos: "rl", cw: false, arm: 0, x: 0.28, y: 0.74 },
  { pos: "fl", cw: true, arm: 0, x: 0.28, y: 0.26 },
];
/** two motors on one arm: the upper one outside in the drawing, the lower one inside, opposite direction */
const coaxial = (arms: [pos: string, cw: boolean, outer: number, inner: number, y: number][]): Motor[] => [
  ...arms.map(([pos, cw, x, , y]) => ({ pos, cw, arm: 0, level: "above" as const, x, y })),
  ...arms.map(([pos, cw, , x, y]) => ({ pos, cw: !cw, arm: 0, level: "below" as const, x, y })),
];

export const LAYOUTS: Record<number, Motor[]> = {
  [FrameType.QUAD_X]: quad,
  [FrameType.HEXA_X]: [single("rr", 150, false), single("fr", 30, false), single("rl", 210, true), single("fl", 330, true), single("r", 90, true), single("l", 270, false)],
  [FrameType.OCTO_X]: Array.from({ length: 8 }, (_, i) => single("ring", 22.5 + 45 * i, i % 2 === 0, i + 1)),
  [FrameType.Y6]: coaxial([["rear", false, 0.38, 0.62, 0.84], ["fr", true, 0.87, 0.64, 0.16], ["fl", true, 0.13, 0.36, 0.16]]),
  [FrameType.X8]: coaxial([["rr", true, 0.87, 0.64, 0.84], ["fr", false, 0.87, 0.64, 0.16], ["rl", false, 0.13, 0.36, 0.84], ["fl", true, 0.13, 0.36, 0.16]]),
};

export const OUT_KEYS = Array.from({ length: 8 }, (_, i) => `motorOut${i + 1}`);

/** the map can be used: all 0 = the default one, else an output of its own for every motor (ml_map() of the firmware) */
export function mapOk(n: number, out: number[], outputs = 8) {
  const own = out.slice(0, n);
  if (own.every((o) => o === 0)) return n <= outputs;
  return own.every((o) => o >= 1 && o <= outputs) && new Set(own).size === n;
}
