/**
 * How late a frame of the app is: the rule of the firmware (App/telemetry/app_time.c), step by step.
 * test: sim/appTime.test.ts, with the cases of test_app_time.c.
 */
import { STEP_MS, STEPS } from "../link/appClock";

const WRAP_MS = STEP_MS * STEPS;
const EDGE_MS = 150;
const DRIFT_DIV = 2000;
const RELEARN_MS = 3000;
/** a frame later than this is dropped */
export const APP_OLD_MS = 250;

export class AppTime {
  private last: { code: number; at: number; late: number } | null = null;
  private oldSince: number | null = null;

  /** delay in ms of a frame with this time byte that arrives at `now` (ms); 0 without a time */
  late(code: number, now: number, mayRelearn: boolean): number {
    if (code === 0) return 0;
    const late = this.last ? this.relearn(this.next(code, now, this.last), now, mayRelearn) : 0;
    this.last = { code, at: now, late };
    return late;
  }

  private next(code: number, now: number, p: { code: number; at: number; late: number }) {
    const dt = Math.max(0, now - p.at);
    const total = p.late + dt - ((code + STEPS - p.code) % STEPS) * STEP_MS;
    if (total <= 0) return 0;                    // the fastest so far: the new reference
    const l = total % WRAP_MS;
    return l > WRAP_MS - EDGE_MS ? 0 : Math.max(0, l - dt / DRIFT_DIV);
  }

  private relearn(late: number, now: number, allowed: boolean) {
    if (late <= APP_OLD_MS) { this.oldSince = null; return late; }
    this.oldSince ??= now;
    if (!allowed || now - this.oldSince < RELEARN_MS) return late;
    this.oldSince = null;
    return 0;
  }
}
