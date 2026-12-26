import { useT } from "../i18n";
import { drone } from "../link/drone";
import { LAYOUTS, OUT_KEYS, mapOk } from "../protocol/motorLayout";
import { ParamSelect } from "../screens/settings/params";
import { useDrone } from "./hooks";

/** Settings › Controls: the ESC output of every motor of the chosen layout. */
export function MotorOutputs() {
  const { t } = useT();
  useDrone();
  const n = (LAYOUTS[Math.round(drone.param("motorLayout"))] ?? LAYOUTS[0]).length;
  const keys = OUT_KEYS.slice(0, n);
  const ok = mapOk(n, keys.map((k) => Math.round(drone.param(k))));
  return (
    <details style={{ padding: "10px 0" }}>
      <summary style={{ cursor: "pointer", minHeight: 32 }}>{t("controls.outputs")}</summary>
      <p className="small muted" style={{ margin: "6px 0" }}>{t("controls.outputsHint")}</p>
      {!ok && <div className="banner warn" role="status">{t("controls.outputsBad")}</div>}
      {keys.map((k) => <ParamSelect key={k} k={k} />)}
    </details>
  );
}
