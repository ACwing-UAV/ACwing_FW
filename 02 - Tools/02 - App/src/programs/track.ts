/** Where the drone went since the program began, from the speed it reports (NAV, 5 Hz): the drone sends no position
 *  indoors. Good for a drawing, a few cm off per metre. Forward and right of the heading at the start. Pure module. */
export interface Spot { fwd: number; right: number; deg: number }
/** a gap in the data longer than this is not filled in */
const GAP_S = 0.6;
const STEP_M = 0.04;

export class Track {
  now: Spot = { fwd: 0, right: 0, deg: 0 };
  trail: { fwd: number; right: number }[] = [{ fwd: 0, right: 0 }];
  private last: { at: number; n: number; e: number } | null = null;

  constructor(private heading0: number) {}

  nav(velNed: readonly number[], at: number) {
    const [n, e] = velNed, l = this.last;
    this.last = { at, n, e };
    const dt = l ? (at - l.at) / 1000 : 0;
    if (!l || dt <= 0 || dt > GAP_S) return;
    const a = (this.heading0 * Math.PI) / 180, dn = ((l.n + n) / 2) * dt, de = ((l.e + e) / 2) * dt;
    const fwd = this.now.fwd + dn * Math.cos(a) + de * Math.sin(a), right = this.now.right - dn * Math.sin(a) + de * Math.cos(a);
    this.now = { ...this.now, fwd, right };
    const p = this.trail[this.trail.length - 1];
    if (Math.hypot(fwd - p.fwd, right - p.right) >= STEP_M) this.trail = [...this.trail, { fwd, right }];
  }

  turn(headingDeg: number) {
    this.now = { ...this.now, deg: headingDeg - this.heading0 };
  }
}
