import { useEffect, useLayoutEffect, useRef, useState, type ReactNode, useSyncExternalStore } from "react";
import { Icon } from "./icons";
import { onGripLoss } from "../input/gripLoss";
import { useT } from "../i18n";
import { CommandError } from "../link/drone";
import { commandErrorToast } from "./commandError";

/* ---------- small pieces ---------- */

export function Switch({ checked, onChange, label, disabled }: { checked: boolean; onChange: (v: boolean) => void; label: string; disabled?: boolean }) {
  return <button type="button" role="switch" className="switch" aria-checked={checked} aria-label={label} disabled={disabled} onClick={() => onChange(!checked)} />;
}

export function Seg<T extends string | number>({ value, options, onChange, label, full }: {
  value: T; options: { v: T; label: string; disabled?: boolean }[]; onChange: (v: T) => void; label: string; full?: boolean;
}) {
  return (
    <div className={`seg${full ? " full" : ""}`} role="group" aria-label={label}>
      {options.map((o) => (
        <button key={String(o.v)} type="button" aria-pressed={o.v === value} disabled={o.disabled} onClick={() => onChange(o.v)}>{o.label}</button>
      ))}
    </div>
  );
}

export function Dot({ state }: { state: "ok" | "warn" | "fail" | "na" }) {
  return <span className={`dot ${state === "ok" ? "" : state}`} aria-hidden="true" />;
}

export function GpsBadge() {
  return <span className="badge">GPS</span>;
}

export function Row({ label, hint, children, badge, first }: { label: ReactNode; hint?: ReactNode; children?: ReactNode; badge?: ReactNode; first?: boolean }) {
  return (
    <div className={`row${first ? " first" : ""}`}>
      {badge}
      <div className="grow">
        <span className="label">{label}</span>
        {hint && <span className="hint">{hint}</span>}
      </div>
      {children}
    </div>
  );
}

let sliderId = 0;
export function SliderRow({ label, value, min, max, step, format, onChange, onCommit, hint, badge, disabled }: {
  label: string; value: number; min: number; max: number; step: number; format: (v: number) => string; onChange?: (v: number) => void;
  onCommit?: (v: number) => void; hint?: string; badge?: ReactNode; disabled?: boolean;
}) {
  const [id] = useState(() => `sl${++sliderId}`);
  const [local, setLocal] = useState(value);
  const dragging = useRef(false);
  useEffect(() => {
    if (!dragging.current) setLocal(value);
  }, [value]);
  const commit = () => {
    dragging.current = false;
    if (Math.abs(local - value) > step / 2) onCommit?.(local);
  };
  return (
    <div className="row col">
      <div className="head">
        {badge}
        <label htmlFor={id} className="label" style={{ flex: 1 }}>{label}</label>
        <span className="value">{format(local)}</span>
      </div>
      <input id={id} type="range" min={min} max={max} step={step} value={local} disabled={disabled}
        onChange={(e) => { dragging.current = true; const v = +e.target.value; setLocal(v); onChange?.(v); }}
        onPointerUp={commit} onKeyUp={commit} onBlur={() => dragging.current && commit()} />
      {hint && <span className="hint">{hint}</span>}
    </div>
  );
}

/* ---------- slide to confirm (arm / disarm) ---------- */

/** how long a confirmed slide waits at the end for the new state before it goes back (command lost or refused late) */
export const SLIDE_HOLD_MS = 1500;

/**
 * Slide to arm / disarm. Once confirmed, the knob stays at the end until `armed` changes: the drone's new state
 * arrives with the telemetry (ACK, then FLIGHT), and a knob sent back to the start in the meantime showed the old
 * state for a moment (the "flash" on arm and disarm). The armed knob sits where the unarmed one ends, so the swap is
 * seamless. onConfirm may return the command's promise: `false` (refused, see useCommand) sends the knob back at once.
 */
export function SlideToConfirm({ label, aria, onConfirm, armed, disabled, compact }: {
  label: string; aria: string; onConfirm: () => unknown; armed?: boolean; disabled?: boolean; compact?: boolean;
}) {
  const track = useRef<HTMLDivElement>(null);
  const [x, setX] = useState(0);
  const [held, setHeld] = useState(false);
  const start = useRef<number | null>(null);
  const holdTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const max = () => (track.current ? track.current.clientWidth - (compact ? 46 : 60) : 200);
  const release = () => {
    if (holdTimer.current) clearTimeout(holdTimer.current);
    holdTimer.current = null;
    setHeld(false);
    setX(0);
  };
  // the new state is here: back to the start of the other side before the browser paints (no frame in between)
  useLayoutEffect(release, [armed]);
  useEffect(() => () => { if (holdTimer.current) clearTimeout(holdTimer.current); }, []);
  const confirm = () => {
    setX(max());
    setHeld(true);
    if (holdTimer.current) clearTimeout(holdTimer.current);
    holdTimer.current = setTimeout(release, SLIDE_HOLD_MS);
    void Promise.resolve(onConfirm()).then((ok) => { if (ok === false) release(); }, release);
  };
  const end = () => {
    if (start.current === null) return;
    start.current = null;
    if (x > max() * 0.85) confirm();
    else setX(0);
  };
  const dir = armed ? -1 : 1;
  return (
    <div ref={track} className={`slide${armed ? " armed" : ""}`} role="slider" aria-label={aria} aria-valuemin={0} aria-valuemax={100}
      aria-valuenow={Math.round((x / Math.max(1, max())) * 100)} aria-disabled={disabled} tabIndex={0}
      style={compact ? { height: 46, borderRadius: 23 } : undefined}
      onKeyDown={(e) => { if (!disabled && !held && (e.key === "Enter" || e.key === " " || e.key === (armed ? "ArrowLeft" : "ArrowRight"))) { e.preventDefault(); confirm(); } }}
      onPointerDown={(e) => { if (disabled || held) return; start.current = e.clientX; (e.target as Element).setPointerCapture?.(e.pointerId); }}
      onPointerMove={(e) => { if (start.current === null) return; setX(Math.max(0, Math.min(max(), (e.clientX - start.current) * dir))); }}
      onPointerUp={end} onPointerCancel={() => { start.current = null; setX(0); }}>
      <span className="lbl" style={compact ? { fontSize: 12 } : undefined}>{label}</span>
      <span className="knob" style={{
        ...(armed ? { left: "auto", right: 5 + x } : { left: 5 + x }),
        ...(compact ? { width: 36, height: 36 } : {}),
      }}>
        <Icon name={armed ? "arrowL" : "arrowR"} size={20} stroke={2.4} />
      </span>
    </div>
  );
}

/* ---------- hold-to-activate (motor kill) ---------- */

/** Acts after `ms` of uninterrupted hold. The hold is cancelled when the pointer or the focus is lost and when the
 * button leaves the screen: a FLIP that is no longer offered must not start. */
export function HoldButton({ ms, onHold, children, className, label }: { ms: number; onHold: () => void; children: ReactNode; className?: string; label?: string }) {
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const [pct, setPct] = useState(0);
  const raf = useRef(0);
  const t0 = useRef(0);
  const stop = () => {
    if (timer.current) clearTimeout(timer.current);
    timer.current = null;
    cancelAnimationFrame(raf.current);
    setPct(0);
  };
  useEffect(() => {
    const off = onGripLoss(stop);
    return () => { off(); stop(); };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  const begin = () => {
    if (timer.current) return;        // a second finger: the running hold goes on (its timer would be lost and fire)
    t0.current = performance.now();
    const step = () => {
      setPct(Math.min(100, ((performance.now() - t0.current) / ms) * 100));
      raf.current = requestAnimationFrame(step);
    };
    raf.current = requestAnimationFrame(step);
    timer.current = setTimeout(() => { stop(); onHold(); }, ms);
  };
  return (
    <button type="button" className={className} aria-label={label} onPointerDown={begin} onPointerUp={stop} onPointerLeave={stop} onPointerCancel={stop}
      onLostPointerCapture={stop} onBlur={stop}
      onKeyDown={(e) => { if ((e.key === "Enter" || e.key === " ") && !timer.current) begin(); }} onKeyUp={stop}
      style={{ backgroundImage: pct ? `linear-gradient(90deg, rgba(255,77,79,.35) ${pct}%, transparent ${pct}%)` : undefined }}>
      {children}
    </button>
  );
}

/* ---------- modal ---------- */

export function Confirm({ title, body, yes, onYes, onNo, danger }: { title: string; body?: string; yes: string; onYes: () => void; onNo: () => void; danger?: boolean }) {
  const { t } = useT();
  return (
    <div className="modal-back" role="dialog" aria-modal="true" aria-label={title} onClick={onNo}>
      <div className="modal" onClick={(e) => e.stopPropagation()}>
        <h2 className="card-title">{title}</h2>
        {body && <p style={{ margin: 0, color: "var(--text-2)" }}>{body}</p>}
        <div className="btn-row end">
          <button className="btn" onClick={onNo} autoFocus>{t("common.cancel")}</button>
          <button className={`btn ${danger ? "danger" : "primary"}`} onClick={onYes}>{yes}</button>
        </div>
      </div>
    </div>
  );
}

/* ---------- toasts ---------- */

type Toast = { id: number; text: string; level: "info" | "warn" | "error" | "critical" };
let toasts: Toast[] = [];
let tid = 0;
const tl = new Set<() => void>();
export const toast = (text: string, level: Toast["level"] = "info") => {
  const id = ++tid;
  toasts = [...toasts.slice(-3), { id, text, level }];
  tl.forEach((l) => l());
  setTimeout(() => {
    toasts = toasts.filter((x) => x.id !== id);
    tl.forEach((l) => l());
  }, level === "info" ? 3000 : 6000);
};

export function Toasts() {
  const list = useSyncExternalStore((f) => { tl.add(f); return () => tl.delete(f); }, () => toasts);
  return (
    <div className="toasts" role="status" aria-live="polite">
      {list.map((x) => (
        <div key={x.id} className={`toast ${x.level}`}>
          <Dot state={x.level === "info" ? "ok" : x.level === "warn" ? "warn" : "fail"} />
          <span>{x.text}</span>
        </div>
      ))}
    </div>
  );
}

/** Runs a drone command and turns a refusal into a readable toast. Returns true on success. */
export function useCommand() {
  const { t } = useT();
  return async (p: Promise<unknown>, okText?: string) => {
    try {
      await p;
      if (okText) toast(okText);
      return true;
    } catch (e) {
      if (e instanceof CommandError && e.result === "superseded") return false;   // the pilot has asked for something else
      if (e instanceof CommandError) {
        const m = commandErrorToast(e, t);
        toast(m.text, m.level);
      } else {
        console.warn("command:", e);                       // the raw text stays in the console
        toast(t("cmdError.other"), "error");
      }
      return false;
    }
  };
}
