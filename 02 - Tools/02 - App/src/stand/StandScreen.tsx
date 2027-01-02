/**
 * The tuning stand (#/stand, ADR 0030): one axis of the drone, held by the printed stand, moved by a test signal.
 * The command arms the drone by itself. Leaving the page, or the app, stops the motors.
 * While the test runs the stop is in the bar at the bottom (ui/KillOverlay.tsx): "Stop the test" between two KILL.
 */
import { useEffect, useRef, useState } from "react";
import { eventText } from "../alerts/alerts";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { useDrone, useViewport } from "../ui/hooks";
import { Icon } from "../ui/icons";
import { Dot, Seg, SlideToConfirm, useCommand } from "../ui/kit";
import { AXES, blockers, lastFailure, onStand, phaseAt, PHASE_S, REPEAT_N, REPEAT_PCT, results, spreadPct, TEST_S, type Axis } from "./standTest";
import { StandPicture } from "./StandPicture";

const TICKS = ["clamped", "free", "cables", "away"] as const;
const PARTS = ["idle", "rise", "level", "signal"] as const;

/** results older than this are not shown: the drone was mounted again, or changed */
let since = 0;

/** seconds since the test began, 0 = none */
function useElapsed(running: boolean) {
  const from = useRef(0);
  const [, tick] = useState(0);
  useEffect(() => {
    if (!running) { from.current = 0; return; }
    from.current = Date.now();
    const id = setInterval(() => tick((n) => n + 1), 100);
    return () => clearInterval(id);
  }, [running]);
  return running && from.current ? (Date.now() - from.current) / 1000 : 0;
}

/** the motors never go on without this page */
function useStopOnLeave(running: boolean) {
  const starting = useRef(false);
  const on = useRef(running);
  on.current = running;
  useEffect(() => () => { if (on.current || starting.current) drone.disarm().catch(() => undefined); }, []);
  return starting;
}

function Running({ elapsed }: { elapsed: number }) {
  const { t } = useT();
  const { phase, done } = phaseAt(elapsed);
  return (
    <section className="card" role="status">
      <h2>{t("stand.running")}</h2>
      {PARTS.map((p, i) => (
        <div key={p} className="stand-part" aria-current={i === phase ? "step" : undefined}>
          <span>{t(`stand.part.${p}`)}</span><span className="num muted">{Math.round(PHASE_S[i])} s</span>
          <i><b style={{ width: `${done[i] * 100}%` }} /></i>
        </div>
      ))}
      <p className="hint">{t("stand.runningHint")}</p>
    </section>
  );
}

function Results() {
  const { t, lang } = useT();
  const s = useDrone();
  const [, redraw] = useState(0);
  const all = results(s.events, since);
  const n = (v: number | null, d: number) => (v === null ? "–" : new Intl.NumberFormat(lang, { minimumFractionDigits: d, maximumFractionDigits: d }).format(v));
  return (
    <section className="card">
      <h2>{t("stand.results")}</h2>
      {!all.length ? <p className="hint">{t("stand.noResults", { n: REPEAT_N })}</p> : (
        <>
          <div style={{ overflowX: "auto" }}>
            <table className="stand-table">
              <thead><tr><th>{t("stand.axis")}</th><th>{t("stand.gain")}<small>rad/s²</small></th><th>{t("stand.lag")}<small>ms</small></th><th>{t("stand.delay")}<small>ms</small></th><th>{t("stand.err")}<small>%</small></th></tr></thead>
              <tbody>
                {all.map((r) => (
                  <tr key={r.id}><td>{t(`stand.${r.axis}`)}</td><td>{n(r.gain, 0)}</td><td>{n(r.lagMs, 1)}</td><td>{n(r.delayMs, 1)}</td><td>{n(r.errPct, 1)}</td></tr>
                ))}
              </tbody>
            </table>
          </div>
          {AXES.map((a) => {
            const count = all.filter((r) => r.axis === a).length, pct = spreadPct(all, a);
            if (!count) return null;
            const state = pct !== null && pct > REPEAT_PCT ? "fail" : count < REPEAT_N ? "warn" : "ok";
            const key = state === "fail" ? "stand.disagree" : state === "warn" ? "stand.repeat" : "stand.agree";
            return <div key={a} className="stand-line"><Dot state={state} /><span>{t(key, { axis: t(`stand.${a}`), n: count, of: REPEAT_N, pct: n(pct, 0) })}</span></div>;
          })}
          <p className="hint">{t("stand.resultsHint")}</p>
          <button className="btn small" style={{ alignSelf: "flex-start" }} onClick={() => { since = Date.now(); redraw((x) => x + 1); }}>{t("stand.clear")}</button>
        </>
      )}
    </section>
  );
}

export function StandScreen() {
  const { t, lang } = useT();
  const s = useDrone();
  const vp = useViewport();
  const run = useCommand();
  const [axis, setAxis] = useState<Axis>("roll");
  const [ticks, setTicks] = useState<Record<string, boolean>>({});
  const running = onStand(s.flight);
  const starting = useStopOnLeave(running);
  const elapsed = useElapsed(running);
  const stops = blockers(s);
  const ready = drone.canStand && !stops.length && TICKS.every((k) => ticks[k]);
  const failure = running ? null : lastFailure(s.events, since);

  const mount = (a: Axis) => { setAxis(a); setTicks({}); };            // the drone has to be turned: look at everything again
  const start = async () => {
    starting.current = true;
    const ok = await run(drone.stand(AXES.indexOf(axis)));
    starting.current = false;
    return ok;
  };
  const angle = s.attitude ? (axis === "roll" ? s.attitude.rollRight : s.attitude.pitchUp) : null;

  return (
    <div className="page">
      <header className="topbar">
        <a className="btn icon" href="#/settings/calibration" aria-label={t("common.back")}><Icon name="back" /></a>
        <h1 style={{ fontSize: vp.wide ? 22 : 19, flex: 1 }}>{t("stand.title")}</h1>
        <span className="num">{angle === null ? "–" : `${new Intl.NumberFormat(lang, { maximumFractionDigits: 1, minimumFractionDigits: 1 }).format(Math.round(angle * 10) / 10 + 0)}°`}</span>
      </header>
      <main className="content">
        {!drone.canStand && <div className="banner warn">{t(s.link === "idle" ? "stand.connectFirst" : "stand.oldFirmware")}</div>}
        {failure && <div className="banner warn" role="alert">{eventText(failure, lang)}</div>}
        <div className="grid" style={{ gridTemplateColumns: vp.wide ? "minmax(0,1fr) minmax(0,1fr)" : "minmax(0,1fr)", alignItems: "start" }}>
          {running ? <Running elapsed={elapsed} /> : (
            <section className="card">
              <h2>{t("stand.mount")}</h2>
              <Seg<Axis> label={t("stand.axis")} full value={axis} onChange={mount} options={AXES.map((a) => ({ v: a, label: t(`stand.${a}`) }))} />
              <div style={{ display: "flex", justifyContent: "center" }}><StandPicture axis={axis} label={t(`stand.mount_${axis}`)} /></div>
              <p className="hint">{t(`stand.mount_${axis}`)}</p>
              {TICKS.map((k) => (
                <label key={k} className="choice"><input type="checkbox" checked={!!ticks[k]} onChange={(e) => setTicks({ ...ticks, [k]: e.target.checked })} />{t(`stand.tick.${k}`)}</label>
              ))}
              {drone.canStand && stops.map((b) => <div key={b} className="stand-line"><Dot state="fail" /><span>{t(`stand.stop.${b}`)}</span></div>)}
              <div className="banner crit"><span>{t("stand.warning", { s: Math.round(TEST_S) })}</span></div>
              <SlideToConfirm label={t("stand.start")} aria={t("stand.start")} disabled={!ready} armed={running} onConfirm={start} />
            </section>
          )}
          <Results />
        </div>
      </main>
    </div>
  );
}
