/** "Find the drone": the motors play a siren for a minute, on the ground (command FIND, firmware 0.56). */
import { useEffect, useState } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { ArmState } from "../protocol/ids";
import { useDrone } from "./hooks";
import { Row, useCommand } from "./kit";

export const FIND_S = 60;

export function FindDrone() {
  const { t } = useT();
  const s = useDrone();
  const run = useCommand();
  const [, tick] = useState(0);
  const left = Math.ceil(((s.findUntil ?? 0) - Date.now()) / 1000);
  const on = left > 0;
  useEffect(() => {
    if (!on) return;
    const id = setInterval(() => tick((n) => n + 1), 500);
    return () => clearInterval(id);
  }, [on]);
  if (!drone.canFind || s.flight?.arm === ArmState.ARMED) return null;
  return (
    <Row label={t("find.title")} hint={t("find.hint")}>
      <button className={`btn${on ? " primary" : ""}`} aria-pressed={on} onClick={() => run(drone.find(on ? 0 : FIND_S))}>
        {on ? t("find.stop", { s: left }) : t("find.start")}
      </button>
    </Row>
  );
}
