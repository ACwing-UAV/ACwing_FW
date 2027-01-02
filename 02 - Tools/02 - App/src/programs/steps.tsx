/** The steps of the pilot before a program flies, the same for the blocks and for a PC: arm, take off, and the sticks that
 *  the page holds at rest meanwhile. */
import { useEffect, type ReactNode } from "react";
import { useT } from "../i18n";
import { drone, type DroneState } from "../link/drone";
import { onTheGround } from "../link/groundLink";
import { neutral } from "../link/rcGate";
import { ArmSlide } from "../preflight/ArmGate";
import { usePreflight } from "../preflight/usePreflight";
import { ArmState, AutoAction, FF, FlightMode, InputSource } from "../protocol/ids";
import { useCommand } from "../ui/kit";

const HOLDS: readonly number[] = [FlightMode.ALT_HOLD, FlightMode.POS_HOLD];
/** slower than this the drone hovers, m/s */
export const STILL = 0.25;

/** The sticks of this page: at rest, at every drawn frame, as from the cockpit with no finger on it. Without them the
 *  drone would think that the pilot has gone. */
export function useRestingSticks(on: boolean) {
  useEffect(() => {
    if (!on) return;
    let raf = 0;
    const frame = () => {
      const f = drone.getSnapshot().flight;
      const rest = f && (f.flags & FF.IN_AIR || HOLDS.includes(f.mode)) ? 0 : -1000;      // a collective at the bottom, on the ground
      drone.setRc(neutral(rest), rest);
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => { cancelAnimationFrame(raf); drone.closeSticks(); };
  }, [on]);
}

export function Step({ n, title, now, children }: { n: number; title: string; now: number; children?: ReactNode }) {
  return (
    <li className={n < now ? "done" : n === now ? "cur" : ""} aria-current={n === now ? "step" : undefined}>
      <span className="n" aria-hidden="true">{n}</span>
      <div><b>{title}</b>{n === now && children}</div>
    </li>
  );
}

/** why this drone cannot fly a program now: a text of programs.cannot */
export function whyNot(s: DroneState) {
  return onTheGround(s) ? "cable" : s.link === "idle" || !s.caps ? "connect" : !drone.canGuide ? "firmware" : s.flight?.input === InputSource.ELRS ? "radio" : null;
}

/** It takes off and hovers by position: asked once, on the ground. */
export function usePositionMode(able: boolean) {
  const run = useCommand(), f = drone.getSnapshot().flight;
  const ask = able && !!f && f.arm !== ArmState.ARMED && f.mode !== FlightMode.POS_HOLD;
  useEffect(() => { if (ask) void run(drone.setMode(FlightMode.POS_HOLD)); }, [ask]);   // eslint-disable-line react-hooks/exhaustive-deps
}

/** the step of the pilot now: 1 arm, 2 take off, 3 allow */
export function stepNow(s: DroneState) {
  const f = s.flight, armed = f?.arm === ArmState.ARMED, air = armed && !!(f.flags & FF.IN_AIR);
  const steady = air && (f.auto === AutoAction.NONE || f.auto === AutoAction.HOLD) && Math.abs(f.vzMs) < STILL && f.groundSpeedMs < STILL;
  return { armed, air, steady, now: air && f.auto !== AutoAction.TAKEOFF ? 3 : armed ? 2 : 1 };
}

/** Steps 1 and 2, then `children` as the third. from: the route of the page, for the way back from the checks */
export function Steps({ height, from, waits, allow, children }: { height: number; from: string; /** what has not begun yet after the take-off */ waits: string; /** title of step 3 */ allow: string; children: ReactNode }) {
  const { t, lang } = useT();
  const run = useCommand();
  const { s, blockers } = usePreflight();
  const { now } = stepNow(s), rising = s.flight?.auto === AutoAction.TAKEOFF;
  return (
    <ol>
      <Step n={1} now={now} title={t("programs.step.arm")}>
        <p className="hint">{t("programs.armHint")}</p>
        {drone.indoorRules && blockers.length > 0
          ? <a className="btn" href={`#/preflight/${from}`}>{t("preflight.open", { n: blockers.length })}</a>
          : <ArmSlide blockers={[]} />}
      </Step>
      <Step n={2} now={now} title={t("programs.step.takeoff")}>
        <p className="hint">{waits}</p>
        <button className="btn primary big" disabled={rising} onClick={() => run(drone.takeoff(height))}>
          {t(rising ? "programs.rising" : "programs.takeoff", { h: height.toLocaleString(lang, { maximumFractionDigits: 1 }) })}
        </button>
      </Step>
      <Step n={3} now={now} title={allow}>{children}</Step>
    </ol>
  );
}
