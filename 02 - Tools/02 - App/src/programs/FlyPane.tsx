/**
 * The real flight, in steps that the pilot takes one by one: arm, take off, allow the program. The program never does the
 * first two. While it flies, the stop is in the bar at the bottom (ui/KillOverlay.tsx), between the two KILL.
 */
import { useEffect, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { onTheGround } from "../link/groundLink";
import { neutral } from "../link/rcGate";
import { ArmSlide } from "../preflight/ArmGate";
import { usePreflight } from "../preflight/usePreflight";
import { ArmState, AutoAction, BattWarn, FF, FlightMode, InputSource } from "../protocol/ids";
import { Dot, SlideToConfirm, SliderRow, useCommand } from "../ui/kit";
import { AirView, figures } from "./AirView";
import { radiusFor, RADIUS_MAX, type Plan, type Program } from "./program";
import { ProgramMap } from "./ProgramMap";
import { flying, Runner } from "./runner";
import { firstHeight } from "./TryPane";
import { TAKEOFF_MIN } from "./tryout";

const HOLDS: readonly number[] = [FlightMode.ALT_HOLD, FlightMode.POS_HOLD];
/** slower than this the drone hovers, m/s */
const STILL = 0.25;

/** The sticks of this page: at rest, at every drawn frame, as from the cockpit with no finger on it. Without them the
 *  drone would think that the pilot has gone. */
function useRestingSticks(on: boolean) {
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

function Step({ n, title, now, children }: { n: number; title: string; now: number; children?: React.ReactNode }) {
  return (
    <li className={n < now ? "done" : n === now ? "cur" : ""} aria-current={n === now ? "step" : undefined}>
      <span className="n" aria-hidden="true">{n}</span>
      <div><b>{title}</b>{n === now && children}</div>
    </li>
  );
}

function Allow({ program, plan, steady, map, onStart }: { program: Program; plan: Plan; steady: boolean; /** the map of the last flight is not on the page */ map: boolean; onStart: (radius: number) => void }) {
  const { t, lang } = useT();
  const { s } = usePreflight();
  const [radius, setRadius] = useState(() => radiusFor(plan.reach));
  useEffect(() => setRadius(radiusFor(plan.reach)), [program]);   // eslint-disable-line react-hooks/exhaustive-deps
  const n = figures(lang), battery = (s.power?.warn ?? 0) < BattWarn.CRITICAL, fits = radius >= plan.reach, held = s.lease.phase === "held";
  const rows: [boolean, string][] = [
    [steady, t(steady ? "programs.check.still" : "programs.check.moving")],
    [battery, t("programs.check.battery", { pct: s.power ? Math.round(s.power.pct) : "–" })],
    [fits, t(fits ? "programs.check.fits" : "programs.check.out")],
  ];
  if (plan.problem) rows.push([false, t("programs.check.program")]);
  if (!held) rows.unshift([false, t("programs.check.control")]);
  return (
    <>
      <p className="hint">{t("programs.allowHint")}</p>
      {map && <div className="prog-mapbox small"><ProgramMap radius={radius} path={plan.path} drone={{ fwd: 0, right: 0, deg: 0 }} /></div>}
      <SliderRow label={t("programs.radius")} value={radius} min={1} max={RADIUS_MAX} step={1} format={(v) => `${v} m`} onChange={setRadius}
        hint={t("programs.needs", { m: n(plan.reach) })} />
      {rows.map(([ok, text]) => <div key={text} className="stand-line"><Dot state={ok ? "ok" : "fail"} /><span>{text}</span></div>)}
      <SlideToConfirm label={t("programs.start", { r: radius })} aria={t("programs.start", { r: radius })} disabled={rows.some(([ok]) => !ok)} onConfirm={() => onStart(radius)} />
    </>
  );
}

export function FlyPane({ program, plan, onOrder, onClose }: { program: Program; plan: Plan; onOrder: (id: string | null) => void; onClose: () => void }) {
  const { t, lang } = useT();
  const run = useCommand();
  const { s, blockers } = usePreflight();
  const runner = useSyncExternalStore(flying.subscribe, flying.get);
  const r = useSyncExternalStore(runner?.subscribe ?? flying.subscribe, () => runner?.getSnapshot() ?? null);
  const f = s.flight, armed = f?.arm === ArmState.ARMED, air = armed && !!(f.flags & FF.IN_AIR);
  const why = onTheGround(s) ? "cable" : s.link === "idle" || !s.caps ? "connect" : !drone.canGuide ? "firmware" : f?.input === InputSource.ELRS ? "radio" : null;
  const able = why === null;
  useRestingSticks(able);

  // the program never outlives its page
  useEffect(() => () => { flying.get()?.stop(); flying.set(null); }, []);

  // it takes off and hovers by position: asked once, on the ground
  const setMode = able && !!f && !armed && f.mode !== FlightMode.POS_HOLD;
  useEffect(() => { if (setMode) void run(drone.setMode(FlightMode.POS_HOLD)); }, [setMode]);   // eslint-disable-line react-hooks/exhaustive-deps

  const id = r?.order?.id ?? null;
  useEffect(() => { onOrder(id); return () => onOrder(null); }, [id]);   // eslint-disable-line react-hooks/exhaustive-deps

  const begin = (radius: number) => {
    const x = new Runner(drone, program, radius);
    flying.set(x);
    void x.start();
  };
  const height = Math.max(TAKEOFF_MIN, firstHeight(program));
  const steady = air && (f.auto === AutoAction.NONE || f.auto === AutoAction.HOLD) && Math.abs(f.vzMs) < STILL && f.groundSpeedMs < STILL;
  const open = !!r && r.phase !== "ended", landed = !!r && !open && !air;
  const now = air && f.auto !== AutoAction.TAKEOFF ? 3 : armed ? 2 : 1;

  return (
    <section key={open ? "air" : "steps"} className="prog-side" aria-label={t("programs.fly")}>
      {runner && <AirView d={drone} runner={runner} plan={plan} />}
      {landed && (
        <div className="prog-foot">
          <button className="btn" onClick={() => flying.set(null)}>{t("programs.flyAgain")}</button>
          {!armed && <button className="btn primary" onClick={onClose}>{t("programs.toBlocks")}</button>}
        </div>
      )}
      {!open && !landed && (
        <div className="prog-steps">
          {why ? (
            <>
              <p className="banner warn">{t(`programs.cannot.${why}`)}</p>
              {(why === "connect" || why === "cable") && <a className="btn primary" href="#/connect">{t("programs.toConnect")}</a>}
            </>
          ) : (
            <ol>
              <Step n={1} now={now} title={t("programs.step.arm")}>
                <p className="hint">{t("programs.armHint")}</p>
                {drone.indoorRules && blockers.length > 0
                  ? <a className="btn" href="#/preflight/programs">{t("preflight.open", { n: blockers.length })}</a>
                  : <ArmSlide blockers={[]} />}
              </Step>
              <Step n={2} now={now} title={t("programs.step.takeoff")}>
                <p className="hint">{t("programs.takeoffHint")}</p>
                <button className="btn primary big" disabled={f?.auto === AutoAction.TAKEOFF} onClick={() => run(drone.takeoff(height))}>
                  {t(f?.auto === AutoAction.TAKEOFF ? "programs.rising" : "programs.takeoff", { h: height.toLocaleString(lang, { maximumFractionDigits: 1 }) })}
                </button>
              </Step>
              <Step n={3} now={now} title={t("programs.step.allow")}>
                <Allow program={program} plan={plan} steady={steady} map={!runner} onStart={begin} />
              </Step>
            </ol>
          )}
          {!armed && <button className="btn" onClick={onClose}>{t("programs.toBlocks")}</button>}
        </div>
      )}
    </section>
  );
}
