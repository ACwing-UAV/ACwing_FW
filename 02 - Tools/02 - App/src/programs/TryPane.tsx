/** "Try in the simulator": opening it starts the flight of a simulated drone, leaving it ends it. */
import { useEffect, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { AirView } from "./AirView";
import { radiusFor, walk, type Plan, type Program } from "./program";
import { Runner } from "./runner";
import { Tryout } from "./tryout";

/** the height of the first "take off" */
export function firstHeight(p: Program): number {
  const o = walk(p, { battery: () => 100, height: () => 0 }).next().value;
  return o && o.op === "takeoff" ? o.h : 1;
}

const none = { phase: "starting" as const, order: null, n: 0, end: null };
const never = () => () => undefined;

export function TryPane({ program, plan, top, indoor, onOrder, onClose }: {
  program: Program; plan: Plan; top: number; indoor: boolean; onOrder: (id: string | null) => void; onClose: () => void;
}) {
  const { t } = useT();
  const [round, setRound] = useState(0);
  const [now, setNow] = useState<{ tryout: Tryout; runner: Runner } | null>(null);
  const [failed, setFailed] = useState(false);
  useEffect(() => {
    setNow(null);
    setFailed(false);
    const x: Tryout = new Tryout(program, { heightM: firstHeight(program), radiusM: radiusFor(plan.reach), indoor, top }, (runner) => setNow({ tryout: x, runner }));
    x.start().catch((e: unknown) => { console.warn("try-out:", e); setFailed(true); });
    return () => { void x.close(); };
  }, [round]);   // eslint-disable-line react-hooks/exhaustive-deps
  const r = useSyncExternalStore(now?.runner.subscribe ?? never, now?.runner.getSnapshot ?? (() => none));
  const id = r.order?.id ?? null;
  useEffect(() => { onOrder(id); return () => onOrder(null); }, [id]);   // eslint-disable-line react-hooks/exhaustive-deps
  const over = failed || r.phase === "ended";
  return (
    <section className="prog-side" aria-label={t("programs.simulator")}>
      <div className="prog-tag"><b>{t("programs.simulator")}</b><span>{t("programs.simHint")}</span></div>
      {now ? <AirView d={now.tryout.drone} runner={now.runner} plan={plan} /> : <p className="prog-wait">{t(failed ? "programs.simFailed" : "programs.simStart")}</p>}
      <div className="prog-foot">
        {over ? <button className="btn" onClick={() => setRound((n) => n + 1)}>{t("programs.again")}</button>
          : <button className="btn" disabled={!now || r.phase === "landing"} onClick={() => now?.runner.stop()}>{t("programs.stop")}</button>}
        <button className="btn primary" onClick={onClose}>{t("programs.toBlocks")}</button>
      </div>
    </section>
  );
}
