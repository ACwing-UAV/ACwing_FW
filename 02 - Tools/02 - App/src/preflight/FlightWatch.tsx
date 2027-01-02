/**
 * What the app watches from the pre-flight page to the disarm, whatever page is open. It draws nothing.
 *  - the screen stays on (A1), with every drone; if that ends in flight, it says so;
 *  - indoors, the phone battery at BATT_LAND % in flight: LAND, once (A7);
 *  - indoors, the link that starts to fail in flight: sound and vibration, once each time (A8).
 * Nothing is sent and no alarm is given while the ELRS radio flies: the link of the app does not matter then.
 */
import { useEffect, useRef, useSyncExternalStore } from "react";
import { beep } from "../alerts/beep";
import { useT } from "../i18n";
import { haptic } from "../input/haptics";
import { drone } from "../link/drone";
import { useLinkReading } from "../link/linkMonitor";
import { ArmState, AutoAction, FF, InputSource } from "../protocol/ids";
import { useDrone, useRoute } from "../ui/hooks";
import { toast, useCommand } from "../ui/kit";
import { BATT_LAND } from "./checklist";
import { phoneBattery } from "./phoneBattery";
import { screenKeeper } from "./screenKeeper";
import { acceptance } from "./usePreflight";

export function FlightWatch() {
  const { t } = useT();
  const run = useCommand();
  const s = useDrone();
  const [page] = useRoute();
  const link = useLinkReading();
  const phone = useSyncExternalStore(phoneBattery.subscribe, phoneBattery.getSnapshot);
  const screen = useSyncExternalStore(screenKeeper.subscribe, screenKeeper.getSnapshot);

  const session = s.link !== "idle";
  const armed = s.flight?.arm === ArmState.ARMED;
  const appFlies = armed && !!s.caps && drone.indoorRules && !!(s.flight!.flags & FF.IN_AIR) && s.flight!.input !== InputSource.ELRS;

  const awake = session && (armed || page === "preflight" || page === "cockpit" || page === "stand" || page === "programs");
  useEffect(() => screenKeeper.want(awake), [awake]);
  useEffect(() => () => screenKeeper.want(false), []);
  useEffect(() => { if (!session) acceptance.clear(); }, [session]);

  const screenGone = armed && (screen === "refused" || screen === "unsupported");
  useEffect(() => { if (screenGone) toast(t("preflight.screenLost"), "warn"); }, [screenGone]);   // eslint-disable-line react-hooks/exhaustive-deps

  const landed = useRef(false);
  const empty = appFlies && s.link === "connected" && !!phone && !phone.charging && phone.pct <= BATT_LAND;
  useEffect(() => {
    if (!armed) landed.current = false;
    if (!empty || landed.current) return;
    landed.current = true;
    toast(t("preflight.phoneEmpty", { pct: phone!.pct }), "critical");
    if (s.kill.phase === "idle" && s.flight!.auto !== AutoAction.LAND) void run(drone.land());
  }, [armed, empty]);   // eslint-disable-line react-hooks/exhaustive-deps

  const failing = appFlies && link?.grade === "bad";
  useEffect(() => { if (failing) { haptic("warn"); beep(); } }, [failing]);
  return null;
}
