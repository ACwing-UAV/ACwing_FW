/**
 * Control from the PC (ADR 0035), #/programs/pc: link the PC with its code; arm, take off, give it the control; then its
 * orders, one by one. While it flies, the way back is in the bar at the bottom (ui/KillOverlay.tsx), between the two KILL.
 */
import { useEffect, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { endText, figures } from "../programs/AirView";
import { flying } from "../programs/guided";
import { RADIUS_MAX } from "../programs/program";
import { ProgramMap } from "../programs/ProgramMap";
import { stepNow, Steps, usePositionMode, useRestingSticks, whyNot } from "../programs/steps";
import { AutoAction, BattWarn, Reason } from "../protocol/ids";
import { useDrone } from "../ui/hooks";
import { Icon } from "../ui/icons";
import { Dot, SlideToConfirm, SliderRow } from "../ui/kit";
import { byHand, type Invitation } from "./channel";
import { pcLink } from "./control";
import { PcFlight, type Entry, type PcOrder } from "./pcFlight";
import { Scanner } from "./Scanner";
import { canOpenSocket } from "./socket";

type T = (key: string, vars?: Record<string, string | number>) => string;
const HEIGHT = 1, RADIUS = 2;
const SMOOTH = ["done", "user", "land", "pc"];
const SIGN = { now: "▸", done: "✓", cut: "–", refused: "✕" } as const;

export function pcOrderText(o: PcOrder | "land", t: T, lang: string): string {
  if (o === "land") return t("programs.order.land");
  const n = (v: number) => Math.abs(v).toLocaleString(lang, { maximumFractionDigits: 2 }), per = o.speed ? "/s" : "";
  const parts: string[] = [];
  const add = (v: number, plus: string, minus: string, unit: string) => { if (v) parts.push(`${t(v > 0 ? plus : minus)} ${n(v)}${unit}${per}`); };
  add(o.fwd, "programs.dir.forward", "programs.dir.back", " m");
  add(o.left, "programs.dir.left", "programs.dir.right", " m");
  add(o.up, "programs.dir.up", "programs.dir.down", " m");
  add(o.turn, "programs.side.left", "programs.side.right", "°");
  return parts.join(" · ") || t("pc.still");
}

function Link() {
  const { t } = useT();
  const pc = useSyncExternalStore(pcLink.subscribe, pcLink.getSnapshot);
  const [hand, setHand] = useState(false);
  const [address, setAddress] = useState(pcLink.invitation ? `${pcLink.invitation.host}:${pcLink.invitation.port}` : "");
  const [code, setCode] = useState("");
  const [wrong, setWrong] = useState(false);
  const opening = pc.phase === "opening";
  const connect = (to: Invitation) => void pcLink.connect(to);
  const write = () => { const to = byHand(address, code); setWrong(!to); if (to) connect(to); };
  return (
    <div className="pc-link">
      {opening ? <div className="pc-camera"><p role="status">{t("pc.opening")}</p></div>
        : hand ? (
          <form className="pc-hand" onSubmit={(e) => { e.preventDefault(); write(); }}>
            <label>{t("pc.address")}<input className="input" value={address} onChange={(e) => setAddress(e.target.value)} placeholder="192.168.1.7:5771" autoCapitalize="off" autoCorrect="off" spellCheck={false} /></label>
            <label>{t("pc.code")}<input className="input" value={code} onChange={(e) => setCode(e.target.value)} placeholder="ABCD EFGH IJKL MNOP" autoCapitalize="characters" autoCorrect="off" spellCheck={false} /></label>
            {wrong && <p className="banner warn" role="alert">{t("pc.wrong")}</p>}
            <button className="btn primary" type="submit">{t("pc.connect")}</button>
          </form>
        ) : <Scanner key={pc.trouble ?? ""} onFound={connect} />}
      <div className="pc-words">
        {pc.trouble && !opening && <p className="banner warn" role="alert">{t(`pc.trouble.${pc.trouble}`)}</p>}
        <p>{t("pc.how")}</p>
        <code>acwing-tools phone</code>
        {!opening && <button className="btn" onClick={() => setHand(!hand)}>{t(hand ? "pc.scan" : "pc.byHand")}</button>}
        {opening && <button className="btn" onClick={() => pcLink.disconnect()}>{t("common.cancel")}</button>}
        <h2>{t("pc.netTitle")}</h2><p>{t("pc.net")}</p>
        <h2>{t("pc.limitTitle")}</h2><p>{t("pc.limit")}</p>
      </div>
    </div>
  );
}

function Allow({ radius, setRadius, onStart }: { radius: number; setRadius: (m: number) => void; onStart: () => void }) {
  const { t } = useT();
  const s = useDrone();
  const pc = useSyncExternalStore(pcLink.subscribe, pcLink.getSnapshot);
  const { steady } = stepNow(s), battery = (s.power?.warn ?? 0) < BattWarn.CRITICAL;
  const rows: [boolean, string][] = [
    [pc.programs > 0, t(pc.programs > 0 ? "pc.check.program" : "pc.check.noProgram", { name: pc.name })],
    [steady, t(steady ? "programs.check.still" : "programs.check.moving")],
    [battery, t("programs.check.battery", { pct: s.power ? Math.round(s.power.pct) : "–" })],
  ];
  if (s.lease.phase !== "held") rows.unshift([false, t("programs.check.control")]);
  return (
    <>
      <p className="hint">{t("pc.allowHint")}</p>
      {rows.map(([ok, text]) => <div key={text} className="stand-line"><Dot state={ok ? "ok" : "fail"} /><span>{text}</span></div>)}
      <SliderRow label={t("programs.radius")} value={radius} min={1} max={RADIUS_MAX} step={1} format={(v) => `${v} m`} onChange={setRadius} hint={t("pc.unknown")} />
      <SlideToConfirm label={t("pc.give", { r: radius })} aria={t("pc.give", { r: radius })} disabled={rows.some(([ok]) => !ok)} onConfirm={onStart} />
    </>
  );
}

const Line = ({ e }: { e: Entry }) => {
  const { t, lang } = useT();
  return <li className={e.state}><i aria-hidden="true">{SIGN[e.state]}</i><span>{pcOrderText(e.order, t, lang)}{e.state === "refused" && `: ${t(e.reason === Reason.OUT_OF_RANGE ? "pc.outside" : `reasons.${e.reason}`)}`}</span></li>;
};

function Air({ flight, on }: { flight: PcFlight; /** the PC is connected */ on: boolean }) {
  const { t, lang } = useT();
  const s = useDrone();
  const r = useSyncExternalStore(flight.subscribe, flight.getSnapshot);
  const n = figures(lang), f = s.flight, at = flight.track.now, { air } = stepNow(s);
  const state = !air ? "ground" : f?.auto === AutoAction.LAND ? "landing" : f?.auto === AutoAction.NONE ? "hand" : f?.auto === AutoAction.HOLD ? "hover" : "auto";
  const last = r.log.at(-1), now = last?.state === "now" ? pcOrderText(last.order, t, lang) : t(r.phase === "starting" ? "programs.asking" : "pc.waiting");
  return (
    <div className="prog-air">
      <div className={`prog-said${r.end !== null && !SMOOTH.includes(r.end as string) && !(r.end === "silent" && on) ? " warn" : ""}`} role="status">
        {r.end !== null ? <><span>{r.end === "user" ? t("pc.taken") : r.end === "silent" && on ? t("pc.back") : endText(r.end, t)}</span><b>{t(`programs.state.${state}`)}</b></> : <><span>{t("programs.now")}</span><b>{now}</b></>}
      </div>
      <ol className="pc-log" aria-label={t("pc.orders")}>{r.log.slice().reverse().map((e) => <Line key={e.n} e={e} />)}</ol>
      <dl className="prog-kpi">
        <div><dt>{t("programs.kpi.height")}</dt><dd>{n(Math.max(0, f?.altRelM ?? 0))} m</dd></div>
        <div><dt>{t("programs.kpi.away")}</dt><dd>{n(Math.hypot(at.fwd, at.right))} m</dd></div>
        <div><dt>{t("programs.kpi.battery")}</dt><dd>{s.power ? `${Math.round(s.power.pct)} %` : "–"}</dd></div>
        <div><dt>{t("pc.orders")}</dt><dd>{r.n}</dd></div>
      </dl>
    </div>
  );
}

export function PcScreen() {
  const { t } = useT();
  const s = useDrone();
  const pc = useSyncExternalStore(pcLink.subscribe, pcLink.getSnapshot);
  const flight = useSyncExternalStore(flying.subscribe, flying.get) as PcFlight | null;
  const r = useSyncExternalStore(flight?.subscribe ?? flying.subscribe, () => flight?.getSnapshot() ?? null);
  const [radius, setRadius] = useState(RADIUS);
  const { armed, air } = stepNow(s), why = whyNot(s), on = pc.phase === "on";
  useRestingSticks(why === null);
  usePositionMode(why === null);
  // the control of the PC never outlives this page
  useEffect(() => () => { (flying.get() as PcFlight | null)?.close(); flying.set(null); }, []);

  const give = () => {
    flight?.close();
    const x = new PcFlight(drone, pcLink, radius);
    flying.set(x);
    void x.start();
  };
  const open = !!r && r.phase !== "ended", landed = !!r && !open && !air;
  const spot = flight ? flight.track.now : { fwd: 0, right: 0, deg: 0 };
  const linking = !on && !flight;

  return (
    <div className="page programs pc">
      <header className="topbar">
        {!armed && <a className="btn icon" href="#/programs" aria-label={t("common.back")}><Icon name="back" /></a>}
        <h1>{t("pc.title")}</h1>
        {on && <span className="prog-title">{pc.name}{pc.ms !== null && ` · ${pc.ms} ms`}</span>}
        {on && !armed && <button className="btn icon" aria-label={t("pc.disconnect")} title={t("pc.disconnect")} onClick={() => pcLink.disconnect()}><Icon name="close" /></button>}
      </header>
      <main className={linking || why || !canOpenSocket() ? "pc-page" : "prog-main"}>
        {!canOpenSocket() ? <p className="banner">{t("pc.onlyApp")}</p>
          : why ? (
            <>
              <p className="banner warn">{t(`programs.cannot.${why}`)}</p>
              {(why === "connect" || why === "cable") && <a className="btn primary" href="#/connect">{t("programs.toConnect")}</a>}
            </>
          ) : linking ? <Link /> : (
            <>
              <div className="prog-left pc-map"><ProgramMap radius={open ? flight!.radiusM : radius} path={[]} trail={flight?.track.trail} drone={spot} /></div>
              <section key={open ? "air" : "steps"} className="prog-side" aria-label={t("pc.title")}>
                {flight && <Air flight={flight} on={on} />}
                {landed && <div className="prog-foot"><button className="btn primary" onClick={() => { flight!.close(); flying.set(null); }}>{t("programs.flyAgain")}</button></div>}
                {!open && !landed && (
                  <div className="prog-steps">
                    {on ? (
                      <Steps height={HEIGHT} from="pc" waits={t("pc.takeoffHint")} allow={t("pc.allow")}>
                        <Allow radius={radius} setRadius={setRadius} onStart={give} />
                      </Steps>
                    ) : (
                      <>
                        <p className="hint">{t("pc.again")}</p>
                        <button className="btn primary" disabled={pc.phase === "opening"} onClick={() => void pcLink.connect(pcLink.invitation!)}>{t(pc.phase === "opening" ? "pc.opening" : "pc.reconnect")}</button>
                        {pc.trouble && pc.trouble !== "silent" && <p className="banner warn" role="alert">{t(`pc.trouble.${pc.trouble}`)}</p>}
                      </>
                    )}
                  </div>
                )}
              </section>
            </>
          )}
      </main>
    </div>
  );
}
