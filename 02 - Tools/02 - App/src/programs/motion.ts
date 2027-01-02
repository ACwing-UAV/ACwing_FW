/** How the drone runs an order of the guided mode: it speeds up and brakes, 0.8 m/s² (guided.h of the firmware). Pure. */
export const ACC = 0.8;          // m/s²
export const YAW_DPS = 60;
export const V_MIN = 0.1;
export const V_DEFAULT = 0.5;    // m/s
/** the drone stays at the goal this long before it says "done" */
export const SETTLE_S = 0.5;

/** s for d metres at most at v */
export const seconds = (d: number, v: number) => (d <= 0 ? 0 : d < (v * v) / ACC ? 2 * Math.sqrt(d / ACC) : d / v + v / ACC);

/** where the moving point is after t, its speed and its acceleration */
export function along(t: number, d: number, v: number): { s: number; v: number; a: number } {
  const T = seconds(d, v);
  if (t >= T) return { s: d, v: 0, a: 0 };
  const top = Math.min(v, Math.sqrt(d * ACC)), ramp = top / ACC;
  if (t < ramp) return { s: (ACC * t * t) / 2, v: ACC * t, a: ACC };
  if (t > T - ramp) return { s: d - (ACC * (T - t) ** 2) / 2, v: ACC * (T - t), a: -ACC };
  return { s: top * (t - ramp / 2), v: top, a: 0 };
}
