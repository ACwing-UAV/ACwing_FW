/** One KILL button. It acts only after a whole hold that started on it; any doubt about the finger cancels the hold. */
import { useEffect, useRef, useState, type PointerEvent } from "react";
import { useT } from "../i18n";
import { onGripLoss } from "../input/gripLoss";
import { haptic } from "../input/haptics";

/** a finger that slides this far outside the button has left it */
const SLIP_PX = 16;

function outside(el: HTMLElement, e: PointerEvent) {
  const b = el.getBoundingClientRect();
  return e.clientX < b.left - SLIP_PX || e.clientX > b.right + SLIP_PX || e.clientY < b.top - SLIP_PX || e.clientY > b.bottom + SLIP_PX;
}

/** ring around the button, `part` 0..1 */
function Ring({ part }: { part: number }) {
  const rect = { x: 3, y: 3, width: 78, height: 78, rx: 21, fill: "none" };
  return (
    <svg className="kill-ring" viewBox="0 0 84 84" aria-hidden="true">
      <rect {...rect} stroke="var(--bg)" strokeWidth="6" />
      <rect {...rect} stroke="var(--text)" strokeWidth="4" pathLength="100" strokeDasharray={`${part * 100} 100`} />
    </svg>
  );
}

export function KillButton({ side, holdMs, idle, left, onHolding, onKill }: {
  side: "l" | "r";
  holdMs: number;
  /** nothing to stop: shown in its place, without action */
  idle: boolean;
  /** 0..1, time left of a KILL under way; null = none */
  left: number | null;
  onHolding: (on: boolean) => void;
  onKill: () => void;
}) {
  const { t, lang } = useT();
  const [part, setPart] = useState<number | null>(null);
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const raf = useRef(0);
  const finger = useRef<number | null>(null);
  const cb = useRef({ onHolding, onKill });
  cb.current = { onHolding, onKill };

  const stop = () => {
    if (!timer.current) return;
    clearTimeout(timer.current);
    timer.current = null;
    finger.current = null;
    cancelAnimationFrame(raf.current);
    setPart(null);
    cb.current.onHolding(false);
  };
  const begin = (pointer: number | null) => {
    if (timer.current || idle || left !== null) return;      // a second finger: the running hold goes on
    finger.current = pointer;
    const t0 = performance.now();
    const step = () => {
      setPart(Math.min(1, (performance.now() - t0) / holdMs));
      raf.current = requestAnimationFrame(step);
    };
    timer.current = setTimeout(() => { stop(); haptic("warn"); cb.current.onKill(); }, holdMs);
    setPart(0);
    raf.current = requestAnimationFrame(step);
    haptic("tick");
    cb.current.onHolding(true);
  };
  useEffect(() => {
    const off = onGripLoss(stop);
    return () => { off(); stop(); };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  const lift = (e: PointerEvent) => { if (e.pointerId === finger.current) stop(); };

  const time = new Intl.NumberFormat(lang).format(holdMs / 1000);
  const hint = left !== null ? t("kill.waiting") : part !== null ? t("kill.keep") : t("kill.hold", { s: time });
  return (
    <button type="button" className={`kill ${side}${idle ? " idle" : ""}`} disabled={idle} aria-label={`${t("kill.label")}, ${hint}`}
      onPointerDown={(e) => { e.currentTarget.setPointerCapture?.(e.pointerId); begin(e.pointerId); }}
      onPointerMove={(e) => { if (e.pointerId === finger.current && outside(e.currentTarget, e)) stop(); }}
      onPointerUp={lift} onPointerCancel={lift} onLostPointerCapture={lift} onBlur={stop}
      onKeyDown={(e) => { if (e.key === "Enter" || e.key === " ") begin(null); }} onKeyUp={() => { if (finger.current === null) stop(); }}
      onContextMenu={(e) => e.preventDefault()}>
      {(part !== null || left !== null) && <Ring part={left ?? part ?? 0} />}
      <span className="kill-name">{t("kill.label")}</span>
      <small>{hint}</small>
    </button>
  );
}
