/**
 * The motor stop on the screen (HANDOVER_INDOOR.md, A6): two KILL buttons on a layer of their own, mounted once in
 * App.tsx above every screen, dialog and message.
 *  - cockpit with sticks: one beside each stick, also while disarmed (without action), so that their place is known;
 *  - any other page while armed, and the phone held upright: at the two ends of a bar at the bottom.
 *    On the tuning stand the button between them stops the test, and while a program flies it stops the program.
 * What belongs to the stop (hold on, confirmation, waiting for the link) is written here, between the two buttons.
 */
import { useEffect, useLayoutEffect, useState, useSyncExternalStore, type ReactNode } from "react";
import { useT } from "../i18n";
import { drone, type DroneState } from "../link/drone";
import { KILL_SEND_MS, KILL_WAIT_MS, type KillState } from "../link/killSwitch";
import { killRule } from "../link/killRule";
import { flying, type Runner } from "../programs/runner";
import { onStand } from "../stand/standTest";
import { ArmState } from "../protocol/ids";
import { geometry, upright } from "./cockpitGeometry";
import { go, useDrone, useRoute, useSettings, useViewport } from "./hooks";
import { Icon } from "./icons";
import { KillButton } from "./KillButton";
import { useCommand } from "./kit";

/** seconds left of a KILL under way, read again while it runs */
function useTimeLeft(kill: KillState): number {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    if (kill.phase === "idle") return;
    setNow(Date.now());
    const id = setInterval(() => setNow(Date.now()), 100);
    return () => clearInterval(id);
  }, [kill.phase]);
  return kill.phase === "idle" ? 0 : Math.max(0, kill.until - now);
}

/** tells the style sheet what is at the bottom of the screen: pages, messages and dialogs keep clear of it */
function useBottom(what: "sticks" | "bar" | undefined) {
  useLayoutEffect(() => {
    const d = document.documentElement.dataset;
    if (what) d.bottom = what;
    else delete d.bottom;
    return () => { delete d.bottom; };
  }, [what]);
}

const Banner = ({ title, body, seconds }: { title: string; body?: string; seconds?: number }) => {
  const { t } = useT();
  return (
    <div className="kill-banner" role="alert">
      <div><b>{title}</b>{body && <span>{body}</span>}</div>
      {seconds !== undefined && <div className="cnt" aria-hidden="true">{seconds}<small>{t("kill.secondsLeft")}</small></div>}
    </div>
  );
};

/** never null, never changing: no program */
const IDLE: Pick<Runner, "subscribe" | "getSnapshot"> = { subscribe: () => () => undefined, getSnapshot: () => NOTHING };
const NOTHING: ReturnType<Runner["getSnapshot"]> = { phase: "ended", order: null, n: 0, end: null };

function FlightBarButtons({ s, inCockpit }: { s: DroneState; inCockpit: boolean }) {
  const { t } = useT();
  const run = useCommand();
  const inAir = !!s.flight && !!(s.flight.flags & 1);
  const program = useSyncExternalStore(flying.subscribe, flying.get);
  const phase = useSyncExternalStore((program ?? IDLE).subscribe, (program ?? IDLE).getSnapshot).phase;
  if (program && (phase === "starting" || phase === "running")) {
    return (
      <>
        <button className="act halt" onClick={() => program.stop()}>{t("programs.stop")}</button>
        <button className="act" onClick={() => run(program.land())}><Icon name="land" size={22} />{t("cockpit.land")}</button>
      </>
    );
  }
  if (onStand(s.flight)) return <button className="act primary" onClick={() => run(drone.disarm())}>{t("stand.stopTest")}</button>;
  return (
    <>
      {!inCockpit && <button className="act primary" onClick={() => go("cockpit")}>{t("flight.backToCockpit")}</button>}
      <button className="act" disabled={!inAir} onClick={() => run(drone.land())}><Icon name="land" size={22} />{t("cockpit.land")}</button>
    </>
  );
}

export function KillOverlay() {
  const { t } = useT();
  const s = useDrone();
  const st = useSettings();
  const vp = useViewport();
  const [page] = useRoute();
  const [holding, setHolding] = useState(false);
  const [asked, setAsked] = useState(false);

  const armed = s.flight?.arm === ArmState.ARMED;
  const inAir = !!s.flight && !!(s.flight.flags & 1);
  const active = s.kill.phase !== "idle";
  const live = armed || active;
  const inCockpit = page === "cockpit";
  const beside = inCockpit && !upright(vp);
  const shown = live || (beside && s.link !== "idle");
  // before the CAPS frame the drone is not known: the longer, outdoor rule
  const rule = killRule(!!s.caps && drone.indoorRules, inAir, st.killConfirm, onStand(s.flight));
  const leftMs = useTimeLeft(s.kill);
  const asking = asked && armed && !active;

  useEffect(() => { if (!armed) setAsked(false); }, [armed]);
  useBottom(beside ? "sticks" : live ? "bar" : undefined);
  if (!shown) return null;

  const waiting = s.kill.phase === "waiting";
  const stop = () => { setAsked(false); drone.kill(); };
  const button = (side: "l" | "r") => (
    <KillButton side={side} holdMs={rule.holdMs} idle={!live} onHolding={setHolding} onKill={() => (rule.confirm ? setAsked(true) : stop())}
      left={active ? leftMs / (waiting ? KILL_WAIT_MS : KILL_SEND_MS) : null} />
  );

  let banner: ReactNode = null;
  if (waiting) banner = <Banner title={t("kill.pendingTitle")} body={t("kill.pendingBody")} seconds={Math.ceil(leftMs / 1000)} />;
  else if (active) banner = <Banner title={t("kill.sending")} />;
  else if (holding) banner = <Banner title={t(rule.confirm ? "kill.holdingAsk" : "kill.holding")} />;
  else if (asking) banner = <Banner title={t("cockpit.killConfirm")} />;

  let centre: ReactNode = null;
  if (waiting) centre = <button className="act" onClick={drone.cancelKill}><Icon name="close" size={20} />{t("kill.cancel")}</button>;
  else if (asking) {
    centre = (
      <>
        <button className="act stop" onClick={stop}>{t("cockpit.killYes")}</button>
        <button className="act" onClick={() => setAsked(false)}>{t("common.cancel")}</button>
      </>
    );
  } else if (!beside && !active) centre = <FlightBarButtons s={s} inCockpit={inCockpit} />;

  return (
    <div className={`kill-layer ${beside ? "beside" : "flightbar"}${vp.compactCockpit ? " compact" : ""}`} style={geometry(vp)}
      role="group" aria-label={t("kill.label")}>
      {banner && <div className="kill-slot">{banner}</div>}
      {button("l")}
      {(centre || !beside) && <div className="kill-mid">{centre}</div>}
      {button("r")}
    </div>
  );
}
