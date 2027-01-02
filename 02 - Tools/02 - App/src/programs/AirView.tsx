/** What the program does now: the order, the map, the numbers. For the real drone and for the one of the simulator. */
import { useSyncExternalStore } from "react";
import { useT } from "../i18n";
import type { Drone } from "../link/drone";
import { ArmState, AutoAction, FF } from "../protocol/ids";
import type { Order, Plan } from "./program";
import { ProgramMap } from "./ProgramMap";
import type { End } from "./guided";
import type { Runner } from "./runner";

type T = (key: string, vars?: Record<string, string | number>) => string;

export const figures = (lang: string) => (v: number, d = 1) => v.toLocaleString(lang, { minimumFractionDigits: d, maximumFractionDigits: d });

export function orderText(o: Order, t: T, lang: string): string {
  const n = (v: number) => v.toLocaleString(lang, { maximumFractionDigits: 1 });
  switch (o.op) {
    case "takeoff": return t("programs.order.takeoff", { h: n(o.h) });
    case "land": return t("programs.order.land");
    case "move": return t("programs.order.move", { dir: t(`programs.dir.${o.dir}`), m: n(o.m) });
    case "turn": return t("programs.order.turn", { side: t(`programs.side.${o.side}`), deg: n(o.deg) });
    case "hover": return t("programs.order.hover", { s: n(o.s) });
  }
}

export const endText = (e: End, t: T) => (typeof e === "object" ? t("programs.end.refused", { why: t(`reasons.${e.refused}`) }) : t(`programs.end.${e}`));
const SMOOTH: readonly End[] = ["done", "user", "land"];

export function AirView({ d, runner, plan }: { d: Drone; runner: Runner; plan: Plan }) {
  const { t, lang } = useT();
  const s = useSyncExternalStore(d.subscribe, d.getSnapshot);
  const r = useSyncExternalStore(runner.subscribe, runner.getSnapshot);
  const n = figures(lang), f = s.flight, at = runner.track.now;
  const air = f?.arm === ArmState.ARMED && !!(f.flags & FF.IN_AIR);
  const state = !air ? "ground" : f.auto === AutoAction.LAND ? "landing" : f.auto === AutoAction.NONE ? "hand" : f.auto === AutoAction.HOLD ? "hover" : "auto";
  const warn = r.end !== null && !SMOOTH.includes(r.end);
  return (
    <div className="prog-air">
      <div className={`prog-said${warn ? " warn" : ""}`} role="status">
        {r.end !== null ? <><span>{endText(r.end, t)}</span><b>{t(`programs.state.${state}`)}</b></>
          : <><span>{t("programs.now")}</span><b>{r.order ? orderText(r.order, t, lang) : t("programs.asking")}</b></>}
      </div>
      <div className="prog-mapbox"><ProgramMap radius={runner.radiusM} path={plan.path} trail={runner.track.trail} drone={at} /></div>
      <dl className="prog-kpi">
        <div><dt>{t("programs.kpi.height")}</dt><dd>{n(Math.max(0, f?.altRelM ?? 0))} m</dd></div>
        <div><dt>{t("programs.kpi.away")}</dt><dd>{n(Math.hypot(at.fwd, at.right))} m</dd></div>
        <div><dt>{t("programs.kpi.battery")}</dt><dd>{s.power ? `${Math.round(s.power.pct)} %` : "–"}</dd></div>
        <div><dt>{t("programs.kpi.order")}</dt><dd>{r.n} / {plan.orders}</dd></div>
      </dl>
    </div>
  );
}
