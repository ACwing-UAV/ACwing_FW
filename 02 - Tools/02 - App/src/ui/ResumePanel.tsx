/**
 * The cockpit while the pilot has no control (HANDOVER_INDOOR.md, A3): what the drone is doing, by its own report, and
 * the button that takes control back. The rules are in link/controlLease.ts.
 */
import { useEffect, useState } from "react";
import { useT } from "../i18n";
import { drone, type DroneState } from "../link/drone";
import { FLIGHT_FRESH_MS, leaseApplies, type LeaseState } from "../link/controlLease";
import { AutoAction, BattWarn, FS } from "../protocol/ids";
import { Icon } from "./icons";
import { useCommand } from "./kit";

/** offline: the link is being opened again. waiting: the drone answers, the pilot has to take control back. */
export type Paused = { kind: "offline" } | { kind: "waiting"; lease: Exclude<LeaseState, { phase: "held" }> } | null;

export function pausedOf(s: DroneState, indoor: boolean): Paused {
  if (s.link === "reconnecting") return leaseApplies(s.flight, indoor) ? { kind: "offline" } : null;
  return s.lease.phase === "held" ? null : { kind: "waiting", lease: s.lease };
}

const DOING: Partial<Record<number, string>> = {
  [AutoAction.LAND]: "resume.landing", [AutoAction.RTH]: "resume.returning", [AutoAction.TAKEOFF]: "resume.takingOff",
};
const seconds = (ms: number) => Math.max(1, Math.round(ms / 1000));

/** what the drone does without the link: a landing that goes on (landsAlone.ts), or fsAppShort after 1 s, fsAppLong after fsHoverTime */
function failsafePlan() {
  if (drone.landsAlone) return "resume.planLandKept";
  if (drone.param("fsAppShort") > 0.5) return "resume.planLand";
  return drone.param("fsAppLong") > 0.5 ? "resume.planHoverLand" : "resume.planHover";
}

export function PausedBanner({ s, paused }: { s: DroneState; paused: NonNullable<Paused> }) {
  const { t } = useT();
  if (paused.kind === "offline") {
    return (
      <div className="lease-banner crit" role="alert">
        <b>{t("resume.offline")}</b><span>{t(failsafePlan(), { s: drone.hoverTimeS })} {t("kill.stillWorks")}</span>
      </div>
    );
  }
  const { why, lostMs } = paused.lease;
  const what = lostMs === null ? t(`resume.${why}`) : t(`resume.${why}For`, { s: seconds(lostMs) });
  return (
    <div className="lease-banner" role="alert">
      <b>{t(DOING[s.flight?.auto ?? 0] ?? "resume.hovering")}</b><span>{what} {t("resume.how")}</span>
    </div>
  );
}

/** age of the data on the screen, in whole seconds */
function DataAge({ lastRx }: { lastRx: number }) {
  const { t } = useT();
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), 250);
    return () => clearInterval(id);
  }, []);
  return <>{t("resume.dataAge", { s: Math.max(0, Math.floor((now - lastRx) / 1000)) })}</>;
}

/** sticksFree: no finger on a stick, and every input centred (a gamepad too) */
export function PausedActions({ s, paused, sticksFree }: { s: DroneState; paused: NonNullable<Paused>; sticksFree: boolean }) {
  const { t } = useT();
  const run = useCommand();
  if (paused.kind === "offline") return <button className="act" disabled><DataAge lastRx={s.lastRx} /></button>;
  const locked = (s.power?.warn ?? 0) >= BattWarn.EMERGENCY;      // the drone refuses SET_MODE: it lands
  const heard = !!s.flight && !(s.flight.failsafe & FS.APP_LINK) && Date.now() - s.lastRx <= FLIGHT_FRESH_MS;
  const busy = paused.lease.phase === "resuming";
  const landing = s.flight?.auto === AutoAction.LAND;
  return (
    <>
      <button className="act primary resume" disabled={locked || busy || !heard || !sticksFree} title={locked ? t("cockpit.battLocked") : undefined}
        onClick={() => run(drone.resume())}>{t(busy ? "resume.busy" : "resume.button")}</button>
      {!landing && <button className="act narrow" onClick={() => run(drone.land())}><Icon name="land" size={22} stroke={2.2} />{t("cockpit.land")}</button>}
    </>
  );
}
