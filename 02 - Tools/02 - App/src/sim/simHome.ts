/** Return to home and largest distance, as control/rth.c and dist_fence.c of the firmware (without what the simulator never has:
 *  wind that is too strong, a position that is lost, a wrong compass). North and east, m. */
const NEAR = 5, SPEED = 5, SLOW_K = 0.5, FAST_H = 10, FAST_VZ = 1.5;

export interface HomeIn { n: number; e: number; alt: number; rthAlt: number; maxAlt: number; vMax: number; climb: number }
export interface HomeOut { vN: number; vE: number; vz: number; land: boolean }

export class SimReturn {
  private top = 0;
  private phase: "climb" | "fly" | "down" = "climb";

  start(i: HomeIn) {
    this.top = Math.max(i.alt, Math.min(i.rthAlt, i.maxAlt - 0.5));
    this.phase = "climb";
  }
  step(i: HomeIn): HomeOut {
    const d = Math.hypot(i.n, i.e), stay = { vN: 0, vE: 0, vz: 0, land: false };
    if (this.phase === "climb") {
      if (d < NEAR) return { ...stay, land: true };
      if (i.alt < this.top - 0.5) return { ...stay, vz: i.climb };
      this.phase = "fly";
    }
    const v = d > 0.1 ? Math.min(SPEED, i.vMax, SLOW_K * d) / d : 0;
    const to = { vN: -i.n * v, vE: -i.e * v, vz: 0, land: false };
    if (this.phase === "fly" && d < 1.5) this.phase = "down";
    if (this.phase === "fly") return to;
    return i.alt > FAST_H + 0.5 ? { ...to, vz: -FAST_VZ } : { ...to, land: true };
  }
}

/** s to be on the ground at home, rth_eta() */
export function homeEta(i: HomeIn, landVz: number): number {
  const d = Math.hypot(i.n, i.e);
  if (d < NEAR) return i.alt / landVz;
  const top = Math.max(i.alt, Math.min(i.rthAlt, i.maxAlt - 0.5));
  return (top - i.alt) / i.climb + d / Math.min(SPEED, i.vMax) + Math.max(top - FAST_H, 0) / FAST_VZ + Math.min(top, FAST_H) / landVz;
}

/** largest speed away from home with `room` metres left; < 0: back inside */
export const fenceSpeed = (room: number) => (room > 0 ? Math.sqrt(4 * room) : Math.max(0.5 * room, -1));

/** cuts the part of a velocity that goes away from home */
export function fenceCut(vN: number, vE: number, n: number, e: number, max: number): [number, number] {
  const d = Math.hypot(n, e);
  if (d < 1) return [vN, vE];
  const over = (vN * n + vE * e) / d - fenceSpeed(max - d);
  return over <= 0 ? [vN, vE] : [vN - (over * n) / d, vE - (over * e) / d];
}
