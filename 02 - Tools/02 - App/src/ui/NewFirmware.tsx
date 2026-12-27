/** "New firmware": on the pages where the drone is not flown, never in the cockpit nor in the pre-flight page. */
import { useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { ArmState } from "../protocol/ids";
import { newRelease, releases } from "../fwupdate/releases";
import { useDrone } from "./hooks";

export function NewFirmware() {
  const { t } = useT();
  const s = useDrone();
  const rel = newRelease(s, useSyncExternalStore(releases.subscribe, releases.get));
  if (!rel || s.flight?.arm === ArmState.ARMED) return null;
  return (
    <div className="banner" role="status" style={{ alignItems: "center" }}>
      <span style={{ flex: 1 }}>{t("fw.rel.new", { v: rel.version })}</span>
      <a className="btn small" href="#/firmware">{t("fw.rel.open")}</a>
    </div>
  );
}
