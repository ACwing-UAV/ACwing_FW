/**
 * The real flight, in steps that the pilot takes one by one: arm, take off, allow the program. The program never does the
 * first two. While it flies, the stop is in the bar at the bottom (ui/KillOverlay.tsx), between the two KILL.
 */
import { useEffect, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { BattWarn } from "../protocol/ids";
import { useDrone } from "../ui/hooks";
import { Dot, SlideToConfirm, SliderRow } from "../ui/kit";
import { AirView, figures } from "./AirView";
import { radiusFor, RADIUS_MAX, type Plan, type Program } from "./program";
import { ProgramMap } from "./ProgramMap";
import { flying } from "./guided";
import { Runner } from "./runner";
import { stepNow, Steps, usePositionMode, useRestingSticks, whyNot } from "./steps";
import { firstHeight } from "./TryPane";
import { TAKEOFF_MIN } from "./tryout";

function Allow({ program, plan, steady, map, onStart }: { program: Program; plan: Plan; steady: boolean; /** the map of the last flight is not on the page */ map: boolean; onStart: (radius: number) => void }) {
  const { t, lang } = useT();
  const s = useDrone();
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
  const { t } = useT();
  const s = useDrone();
  const runner = useSyncExternalStore(flying.subscribe, flying.get) as Runner | null;
  const r = useSyncExternalStore(runner?.subscribe ?? flying.subscribe, () => runner?.getSnapshot() ?? null);
  const { armed, air, steady } = stepNow(s), why = whyNot(s);
  useRestingSticks(why === null);
  usePositionMode(why === null);

  // the program never outlives its page
  useEffect(() => () => { flying.get()?.stop(); flying.set(null); }, []);

  const id = r?.order?.id ?? null;
  useEffect(() => { onOrder(id); return () => onOrder(null); }, [id]);   // eslint-disable-line react-hooks/exhaustive-deps

  const begin = (radius: number) => {
    const x = new Runner(drone, program, radius);
    flying.set(x);
    void x.start();
  };
  const open = !!r && r.phase !== "ended", landed = !!r && !open && !air;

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
            <Steps height={Math.max(TAKEOFF_MIN, firstHeight(program))} from="programs" waits={t("programs.takeoffHint")} allow={t("programs.step.allow")}>
              <Allow program={program} plan={plan} steady={steady} map={!runner} onStart={begin} />
            </Steps>
          )}
          {!armed && <button className="btn" onClick={onClose}>{t("programs.toBlocks")}</button>}
        </div>
      )}
    </section>
  );
}
