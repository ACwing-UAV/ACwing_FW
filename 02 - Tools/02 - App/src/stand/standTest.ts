/**
 * The test on the tuning stand (ADR 0030, command STAND, firmware 0.57), without the screen: how it goes, what keeps it
 * from starting, and the results, which arrive as events.
 */
import { ArmState, AutoAction, EventCode, InputSource } from "../protocol/ids";
import type { Attitude, EventEntry } from "../link/drone";
import type { ChecksMsg, FlightMsg } from "../protocol/messages";

export const AXES = ["roll", "pitch"] as const;
export type Axis = (typeof AXES)[number];

/** seconds of each part, as control/stand.h: motors at idle, thrust rises, held level, signal. Nothing on the link says which one runs */
export const PHASE_S = [3, 2, 3, 6.3] as const;
export const TEST_S = PHASE_S.reduce((a, b) => a + b, 0);
/** the drone must hang within this angle (SD_START_DEG) */
export const LEVEL_DEG = 10;
/** three results of one axis should agree within this, % */
export const REPEAT_PCT = 10;
export const REPEAT_N = 3;

export const onStand = (f: FlightMsg | null | undefined) => !!f && f.arm === ArmState.ARMED && f.auto === AutoAction.STAND;

/** part that runs after t seconds, and how much of each is done, 0..1 */
export function phaseAt(t: number): { phase: number; done: number[] } {
  let from = 0, phase = PHASE_S.length - 1;
  const done = PHASE_S.map((s, i) => {
    const d = Math.min(1, Math.max(0, (t - from) / s));
    if (d < 1 && phase > i) phase = i;
    from += s;
    return d;
  });
  return { phase, done };
}

export type Blocker = "link" | "armed" | "radio" | "checks" | "angle";

/** What the app can see that the drone would refuse. The drone decides: it checks more than this. */
export function blockers(s: { link: string; flight: FlightMsg | null; checks: ChecksMsg | null; attitude: Attitude | null }): Blocker[] {
  if (s.link !== "connected" || !s.flight) return ["link"];
  const out: Blocker[] = [];
  if (s.flight.arm === ArmState.ARMED) out.push("armed");
  if (s.flight.input === InputSource.ELRS) out.push("radio");
  if (!s.checks?.ready) out.push("checks");
  if (!s.attitude || !(Math.abs(s.attitude.rollRight) <= LEVEL_DEG && Math.abs(s.attitude.pitchUp) <= LEVEL_DEG)) out.push("angle");
  return out;
}

/* ---- results ---- */
export const unpackGain = (arg: number) => ({ axis: AXES[(arg >>> 24) & 1], errPct: ((arg >>> 16) & 0xff) / 10, gain: arg & 0xffff });
export const unpackLag = (arg: number) => ({ lagMs: (arg >>> 16) / 100, delayMs: (arg & 0xffff) / 100 });

export interface StandResult { id: number; at: number; axis: Axis; gain: number; errPct: number; lagMs: number | null; delayMs: number | null }

/** newest first, as the events */
export function results(events: EventEntry[], since = 0): StandResult[] {
  const out: StandResult[] = [];
  for (let i = events.length - 1; i >= 0; i--) {
    const e = events[i];
    if (e.at < since || e.arg === undefined) continue;
    if (e.code === EventCode.STAND_GAIN) out.unshift({ id: e.id, at: e.at, ...unpackGain(e.arg), lagMs: null, delayMs: null });
    else if (e.code === EventCode.STAND_LAG && out[0] && out[0].lagMs === null) Object.assign(out[0], unpackLag(e.arg));
  }
  return out;
}

/** largest difference between the last gains of an axis, % of their mean; null = fewer than two */
export function spreadPct(all: StandResult[], axis: Axis): number | null {
  const g = all.filter((r) => r.axis === axis).slice(0, REPEAT_N).map((r) => r.gain);
  if (g.length < 2) return null;
  return ((Math.max(...g) - Math.min(...g)) / (g.reduce((a, b) => a + b, 0) / g.length)) * 100;
}

/** how the last test ended, if it gave no result */
export function lastFailure(events: EventEntry[], since = 0): EventEntry | null {
  const e = events.find((x) => x.code === EventCode.STAND_GAIN || x.code === EventCode.STAND_ABORTED || x.code === EventCode.STAND_NO_MODEL);
  return e && e.at >= since && e.code !== EventCode.STAND_GAIN ? e : null;
}
