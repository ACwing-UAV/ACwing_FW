/** Armed while the session goes over the cable: the KILL buttons are not shown, because the drone refuses KILL from
 *  there. Say it, and say what does stop the motors. */
import { useT } from "../i18n";
import { onTheGround } from "../link/groundLink";
import { ArmState } from "../protocol/ids";
import { useDrone } from "./hooks";

export function GroundLinkNotice() {
  const { t } = useT();
  const s = useDrone();
  if (!onTheGround(s) || s.flight?.arm !== ArmState.ARMED) return null;
  return (
    <div className="kill-layer flightbar">
      <div className="kill-banner" role="alert" style={{ margin: "0 auto" }}>
        <div><b>{t("ground.armedTitle")}</b><span>{t("ground.armedBody")}</span></div>
      </div>
    </div>
  );
}
