/**
 * Quality of the link in the cockpit (HANDOVER_INDOOR.md, A8), indoors. Always bars and a word, never the colour alone:
 * orange while the link is weak, red only when it fails or is gone.
 */
import { useT } from "../i18n";
import { useLinkReading } from "../link/linkMonitor";
import { InputSource } from "../protocol/ids";
import { useDrone } from "./hooks";

type Look = { cls: "good" | "weak" | "bad"; bars: number; word: string; seconds: number };

function useLook(): Look | null {
  const s = useDrone();
  const r = useLinkReading();
  if (s.link === "idle" || !r) return null;
  if (s.link === "lost" || s.link === "reconnecting") return { cls: "bad", bars: 0, word: "none", seconds: (Date.now() - s.lastRx) / 1000 };
  return { cls: r.grade, bars: { good: 4, weak: 2, bad: 1 }[r.grade], word: r.grade, seconds: r.gradeGapMs / 1000 };
}

const fixed = (v: number, digits: number, lang: string) => v.toLocaleString(lang, { minimumFractionDigits: digits, maximumFractionDigits: digits });

export function LinkBadge() {
  const { t, lang } = useT();
  const look = useLook();
  if (!look) return null;
  return (
    <span className={`link-badge ${look.cls}`} role="img" aria-label={`${t("linkQuality.label")}: ${t(`linkQuality.${look.word}`)}`}>
      <svg width="20" height="16" viewBox="0 0 20 16" aria-hidden="true">
        {[4, 8, 12, 16].map((h, i) => <rect key={h} x={i * 5} y={16 - h} width="4" height={h} rx="1" fill="currentColor" opacity={i < look.bars ? 1 : 0.28} />)}
      </svg>
      {look.cls !== "good" && <><b>{t(`linkQuality.${look.word}`)}</b><span className="num">{fixed(look.seconds, look.bars ? 2 : 0, lang)} s</span></>}
    </span>
  );
}

/** What to do about a weak link in flight, for the status line: null = nothing to say. */
export function useLinkAdvice(on: boolean): { text: string; color: string } | null {
  const { t, lang } = useT();
  const s = useDrone();
  const look = useLook();
  if (!on || !look || !look.bars || look.cls === "good" || s.flight?.input === InputSource.ELRS) return null;
  return { text: t(`linkQuality.${look.cls}Do`, { s: fixed(look.seconds, 2, lang) }), color: look.cls === "bad" ? "var(--crit)" : "var(--warn)" };
}

/** red frame around the cockpit while the link fails */
export function LinkFrame() {
  const look = useLook();
  return look?.cls === "bad" ? <div className="link-frame" aria-hidden="true" /> : null;
}
