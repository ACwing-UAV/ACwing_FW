/** The guided mode of the firmware (ADR 0033, guided.c and fc_guided.c) for the simulated drone, without its errors. */
import { along, seconds, SETTLE_S, V_DEFAULT, V_MIN, YAW_DPS } from "../programs/motion";

export const GUIDED_RADIUS = 5;
export interface GuidedAt { n: number; e: number; alt: number; heading: number; vN: number; vE: number }
/** m and deg, turn + to the left, as on the link */
export interface GuidedMove { fwd: number; left: number; up: number; turn: number; v: number }

const D2R = Math.PI / 180;
const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));

export class SimGuided {
  on = false;
  /** the order that runs, 0 = none, and the last one */
  id = 0;
  last = 0;
  private radius = GUIDED_RADIUS;
  private org = { n: 0, e: 0 };
  private goal = { n: 0, e: 0, alt: 0, heading: 0 };
  private from = { n: 0, e: 0 };
  private v = V_DEFAULT;
  private t = 0;
  private near = 0;
  private turning = 0;
  /** a speed instead of a goal (firmware 0.60), m/s and deg/s, for `left` s more */
  private speed = { fwd: 0, left: 0, up: 0, turn: 0, s: 0 };

  start(a: GuidedAt, radius: number) {
    this.on = true;
    this.id = this.last = 0;
    this.radius = radius || GUIDED_RADIUS;
    this.org = { n: a.n, e: a.e };
    this.from = { ...this.org };
    this.goal = { n: a.n, e: a.e, alt: a.alt, heading: a.heading };
    this.turning = this.t = this.speed.s = 0;
  }

  /** VELOCITY: holds for half a second */
  drive(v: { fwd: number; left: number; up: number; turn: number }) { this.speed = { ...v, s: 0.5 }; }

  /** false: outside the circle, too low or too high */
  order(id: number, m: GuidedMove, top: number): boolean {
    const h = this.goal.heading * D2R;
    const n = this.goal.n + m.fwd * Math.cos(h) + m.left * Math.sin(h), e = this.goal.e + m.fwd * Math.sin(h) - m.left * Math.cos(h);
    const alt = this.goal.alt + m.up, E = 1e-6;
    if ((m.fwd || m.left) && Math.hypot(n - this.org.n, e - this.org.e) > this.radius + E) return false;
    if ((m.up > 0 && alt > top - 0.2 + E) || (m.up < 0 && alt < 0.4 - E)) return false;
    this.from = { n: this.goal.n, e: this.goal.e };
    this.goal = { n, e, alt, heading: this.goal.heading - m.turn };
    this.turning = -m.turn;
    this.v = m.v ? Math.max(V_MIN, m.v) : V_DEFAULT;
    this.t = this.near = 0;
    this.id = this.last = id;
    return true;
  }

  /** What to fly now; done: the order has just been completed. turn in deg/s, + to the right. */
  step(dt: number, a: GuidedAt, vMax: number): { vN: number; vE: number; vz: number; turn: number; done: boolean } {
    if (this.speed.s > 0) return this.driven(dt, a, vMax);
    this.t += dt;
    const g = this.goal, d = Math.hypot(g.n - this.from.n, g.e - this.from.e), p = along(this.t, d, Math.min(this.v, vMax));
    const u = d ? { n: (g.n - this.from.n) / d, e: (g.e - this.from.e) / d } : { n: 0, e: 0 };
    // the simulated drone answers after about 0.5 s: it is told the speed it will need then, as acc_ff of the firmware
    const ahead = p.v + 0.5 * p.a, err = { n: this.from.n + u.n * p.s - a.n, e: this.from.e + u.e * p.s - a.e };
    const turn = clamp(this.turning, -YAW_DPS * dt, YAW_DPS * dt);
    this.turning -= turn;
    const there = Math.hypot(g.n - a.n, g.e - a.e) < 0.1 && Math.hypot(a.vN, a.vE) < 0.1 && Math.abs(g.alt - a.alt) < 0.1 && !this.turning;
    this.near = this.t >= seconds(d, Math.min(this.v, vMax)) && there ? this.near + dt : 0;
    const done = this.id !== 0 && this.near >= SETTLE_S;
    return { vN: u.n * ahead + err.n, vE: u.e * ahead + err.e, vz: clamp((g.alt - a.alt) * 2, -0.5, 0.5), turn: dt ? turn / dt : 0, done };
  }

  private driven(dt: number, a: GuidedAt, vMax: number) {
    const s = this.speed, h = a.heading * D2R;
    s.s -= dt;
    let vN = clamp(s.fwd, -vMax, vMax) * Math.cos(h) + clamp(s.left, -vMax, vMax) * Math.sin(h), vE = clamp(s.fwd, -vMax, vMax) * Math.sin(h) - clamp(s.left, -vMax, vMax) * Math.cos(h);
    const n = a.n - this.org.n, e = a.e - this.org.e;
    if (Math.hypot(n, e) > this.radius - 0.3 && n * vN + e * vE > 0) vN = vE = 0;          // the edge of the circle
    this.from = { n: a.n, e: a.e };                                                       // where it stops afterwards
    this.goal = { n: a.n, e: a.e, alt: a.alt, heading: a.heading };
    this.turning = this.t = this.near = 0;
    return { vN, vE, vz: clamp(s.up, -0.5, 0.5), turn: clamp(-s.turn, -YAW_DPS, YAW_DPS), done: false };
  }
}
