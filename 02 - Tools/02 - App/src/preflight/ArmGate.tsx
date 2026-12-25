/** The place of the arm slide while something is missing: locked, and it says so. In words, not by a faded colour. */
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { Icon } from "../ui/icons";
import { SlideToConfirm, useCommand } from "../ui/kit";
import type { Item } from "./checklist";
import { usePreflight } from "./usePreflight";

export function ArmSlide({ blockers, reasonId, onArmed }: { blockers: Item[]; reasonId?: string; onArmed?: () => void }) {
  const { t } = useT();
  const run = useCommand();
  if (blockers.length) {
    return (
      <div className="slide blocked" role="slider" aria-label={t("preflight.blocked")} aria-disabled="true" aria-describedby={reasonId}
        aria-valuemin={0} aria-valuemax={100} aria-valuenow={0} tabIndex={0}>
        <span className="lbl">{t("preflight.blocked")}</span>
        <span className="knob"><Icon name="lock" size={20} stroke={2.2} /></span>
      </div>
    );
  }
  return (
    <SlideToConfirm label={t("connect.slideToArm")} aria={t("connect.slideToArmAria")}
      onConfirm={async () => { const ok = await run(drone.arm()); if (ok) onArmed?.(); return ok; }} />
  );
}

/** Cockpit of an indoor drone, disarmed: the slide, or the way to the pre-flight page with the number of open points. */
export function CockpitArm({ compact }: { compact: boolean }) {
  const { t } = useT();
  const run = useCommand();
  const { blockers } = usePreflight();
  if (!blockers.length) {
    return <SlideToConfirm compact={compact} label={t("connect.slideToArm")} aria={t("connect.slideToArmAria")} onConfirm={() => run(drone.arm())} />;
  }
  return (
    <a className={`btn preflight-open${compact ? " compact" : ""}`} href="#/preflight">
      <Icon name="lock" size={20} stroke={2.2} />
      <span><b>{t("preflight.blocked")}</b><span>{t("preflight.open", { n: blockers.length })}</span></span>
    </a>
  );
}
