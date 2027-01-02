/**
 * Indoor pre-flight (HANDOVER_INDOOR.md, A7 and A9): the last page before arming an indoor drone. Left what is ready
 * and what is not, right the link, the next thing to do and the arm slide, which never scrolls away.
 */
import { useEffect, useState, type ReactNode } from "react";
import { Capacitor } from "@capacitor/core";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { WEAK_MS, WINDOW_MS, type LinkReading } from "../link/linkQuality";
import { ArmState, CheckState } from "../protocol/ids";
import { go } from "../ui/hooks";
import { Icon } from "../ui/icons";
import { SlideToConfirm, useCommand } from "../ui/kit";
import { ArmSlide } from "./ArmGate";
import { checkCount, cleared, counted, gapTone, type Item } from "./checklist";
import { screenKeeper } from "./screenKeeper";
import { acceptance, failsafeToLand, usePreflight } from "./usePreflight";

const DOT: Record<Item["state"], string> = { ok: "dot", warn: "dot warn", fail: "dot fail", wait: "dot wait", note: "dot note" };

function CheckRow({ item, value, action }: { item: Item; value?: ReactNode; action?: ReactNode }) {
  const { t } = useT();
  const open = !cleared(item);
  return (
    <li className={open && item.state !== "wait" ? item.state : ""}>
      <span className={DOT[item.state]} aria-hidden="true" />
      <span className="grow"><b>{t(`preflight.item.${item.id}`)}</b><span className="hint">{t(`preflight.hint.${item.say}`, item.vars)}</span></span>
      {value !== undefined && <span className="v">{value}</span>}
      {open && action}
    </li>
  );
}

/** the gaps of the last 5 s as bars, newest on the right; the dashed line is the limit */
function GapChart({ link }: { link: LinkReading | null }) {
  const W = 300, H = 90, FULL = 600;                       // ms at the top; a longer gap fills the height
  const y = (ms: number) => H - Math.min(1, ms / FULL) * H;
  return (
    <svg className="gap-chart" viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none" aria-hidden="true">
      <line x1="0" x2={W} y1={H} y2={H} stroke="var(--line-3)" vectorEffect="non-scaling-stroke" />
      {link?.gaps.map((g, i) => {
        const w = Math.max(3, Math.min(6, (g.ms / WINDOW_MS) * W - 1.5));
        return <rect key={i} x={W - (g.ago / WINDOW_MS) * W - w} width={w} y={y(g.ms)} height={H - y(g.ms)} fill={`var(--${gapTone(g.ms)})`} />;
      })}
      <line x1="0" x2={W} y1={y(WEAK_MS)} y2={y(WEAK_MS)} stroke="var(--warn)" strokeWidth="1.5" strokeDasharray="6 4" vectorEffect="non-scaling-stroke" />
    </svg>
  );
}

function LinkCard({ link, item }: { link: LinkReading | null; item: Item }) {
  const { t, lang } = useT();
  const tone = gapTone(link?.gapMs ?? 0);
  const s = ((link?.gapMs ?? 0) / 1000).toLocaleString(lang, { minimumFractionDigits: 2, maximumFractionDigits: 2 });
  return (
    <section className="pf-link" aria-label={t("preflight.item.link")}>
      <div className="head">
        <b>{t("preflight.item.link")}</b>
        <span className="gap"><span className="muted">{t("preflight.gap")}</span> <b className="num" style={tone === "ok" ? undefined : { color: `var(--${tone})` }}>{link ? `${s} s` : "–"}</b></span>
      </div>
      <GapChart link={link} />
      <span className="hint">{t(`preflight.hint.${item.say}`, item.vars)}</span>
    </section>
  );
}

/** the next thing to do in full, the others by name */
function Todo({ id, blockers }: { id: string; blockers: Item[] }) {
  const { t } = useT();
  const [first, ...rest] = blockers;
  if (!first) return null;
  return (
    <div id={id} className={`pf-todo${first.state === "wait" ? "" : " warn"}`} role="status">
      <b>{t(`preflight.todo.${first.say}`, first.vars)}</b>
      {rest.length > 0 && <span>{t("preflight.then", { list: rest.map((r) => t(`preflight.item.${r.id}`)).join(" · ") })}</span>}
    </div>
  );
}

function Header({ right }: { right?: string }) {
  const { t } = useT();
  return (
    <header className="pf-top">
      <a className="btn icon" href="#/connect" aria-label={t("common.back")}><Icon name="back" /></a>
      <h1>{t("preflight.title")}</h1>
      {right && <span className="muted">{right}</span>}
    </header>
  );
}

/** A9: a step of its own, once for each connection */
function BrowserNotice() {
  const { t } = useT();
  const [read, setRead] = useState(false);
  return (
    <div className="page preflight">
      <Header />
      <main className="pf-browser">
        <div>
          <h2>{t("browserStep.title")}</h2>
          <p>{t("browserStep.body")}</p>
          <ul><li>{t("browserStep.p1")}</li><li>{t("browserStep.p2")}</li><li>{t("browserStep.p3")}</li></ul>
        </div>
        <div className="pf-side">
          <label className="pf-check"><input type="checkbox" checked={read} onChange={(e) => setRead(e.target.checked)} />{t("browserStep.accept")}</label>
          <button className="btn primary big" disabled={!read} onClick={() => acceptance.accept("app")}>{t("browserStep.go")}</button>
        </div>
      </main>
    </div>
  );
}

/** next: the page that opens once armed */
export function PreflightScreen({ next = "cockpit" }: { next?: string }) {
  const { t } = useT();
  const run = useCommand();
  const { s, link, items, blockers } = usePreflight();
  const [setting, setSetting] = useState(false);
  const idle = s.link === "idle", outdoor = !!s.caps && !drone.indoorRules;
  const armed = s.flight?.arm === ArmState.ARMED;
  useEffect(() => { if (idle || outdoor) go("connect"); }, [idle, outdoor]);
  if (idle || outdoor) return null;

  const by = (id: Item["id"]) => items.find((i) => i.id === id)!;
  if (!armed && !Capacitor.isNativePlatform() && !by("app").accepted) return <BrowserNotice />;

  const accept = (id: Item["id"]) => <button className="btn" onClick={() => acceptance.accept(id)}>{t("preflight.accept")}</button>;
  const toLand = async () => { setSetting(true); await run(failsafeToLand()); setSetting(false); };
  const failsafe = items.find((i) => i.id === "failsafe");      // absent: the drone lands by itself
  const checks = checkCount(s.checks);
  const failing = s.checks?.items.find((c) => c.state === CheckState.FAIL);
  const need = items.filter(counted);
  const pct = by("battery").vars?.pct;
  return (
    <div className="page preflight">
      <Header right={t("preflight.count", { n: need.filter(cleared).length, total: need.length })} />
      <main className="pf-grid">
        <ul className="pf-list">
          <CheckRow item={by("battery")} value={pct === undefined ? "–" : `${pct} %`} action={by("battery").state === "warn" && accept("battery")} />
          <CheckRow item={by("screen")} value={by("screen").state === "ok" ? t("preflight.on") : undefined}
            action={by("screen").state === "fail" && by("screen").say === "screenRefused" && <button className="btn" onClick={screenKeeper.retry}>{t("preflight.retry")}</button>} />
          <CheckRow item={by("dnd")} />
          {failsafe && <CheckRow item={failsafe} value={failsafe.state === "ok" ? "OK" : undefined}
            action={failsafe.state === "fail" && <button className="btn" disabled={setting} onClick={toLand}>{t("preflight.setLand")}</button>} />}
          <CheckRow item={by("app")} value={by("app").state === "ok" ? "OK" : t("preflight.accepted")} />
          <CheckRow item={failing ? { ...by("drone"), vars: { what: t(`checks.${failing.id}`) }, say: by("drone").state === "fail" ? "droneFailWhat" : by("drone").say } : by("drone")}
            value={checks.total ? `${checks.ok} / ${checks.total}` : undefined} action={<a className="btn" href="#/connect">{t("preflight.show")}</a>} />
        </ul>
        <div className="pf-side">
          <LinkCard link={link} item={by("link")} />
          {!armed && <Todo id="pf-todo" blockers={blockers} />}
          {armed ? (
            <SlideToConfirm armed label={t("cockpit.slideToDisarm")} aria={t("cockpit.slideToDisarmAria")} onConfirm={() => run(drone.disarm())} />
          ) : <ArmSlide blockers={blockers} reasonId="pf-todo" onArmed={() => go(next)} />}
        </div>
      </main>
    </div>
  );
}
