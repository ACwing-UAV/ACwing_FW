/**
 * Pilot inputs: touch sticks, keyboard and gamepad, merged into one RC
 * command. Stick mode, deadband, expo and sensitivity come from the app settings.
 */
import type { RcInput } from "../protocol/commands";
import type { AppSettings } from "../settings/appSettings";

export interface Axes {
  throttle: number; // -1..1
  yaw: number;
  pitch: number; // + forward
  roll: number; // + right
}

export const ZERO: Axes = { throttle: 0, yaw: 0, pitch: 0, roll: 0 };

/** Physical stick positions (x right, y up, both -1..1) → axes, for Mode 1 or Mode 2. */
export function sticksToAxes(left: { x: number; y: number }, right: { x: number; y: number }, mode: 1 | 2): Axes {
  return mode === 2
    ? { throttle: left.y, yaw: left.x, pitch: right.y, roll: right.x }
    : { throttle: right.y, yaw: left.x, pitch: left.y, roll: right.x };
}

export function shape(v: number, deadbandPct: number, expoPct: number, gain = 1) {
  const db = deadbandPct / 100;
  const a = Math.abs(v);
  if (a <= db) return 0;
  const x = (a - db) / (1 - db);
  const e = expoPct / 100;
  return Math.sign(v) * Math.min(1, ((1 - e) * x + e * x * x * x) * gain);
}

/** Merges sources (largest magnitude wins per axis) and applies the stick feel. Throttle keeps its full range;
 * `throttle`, when given, replaces the merged one (ThrottleArbiter). */
export function toRc(sources: Axes[], s: Pick<AppSettings, "deadband" | "expo" | "sensitivity">, throttle?: number): RcInput {
  const pick = (k: keyof Axes) => sources.reduce((best, src) => (Math.abs(src[k]) > Math.abs(best) ? src[k] : best), 0);
  const g = s.sensitivity / 100 / 0.7; // 70 % = nominal gain 1
  return {
    throttle: Math.round(shape(throttle ?? pick("throttle"), s.deadband, 0) * 1000),
    yaw: Math.round(shape(pick("yaw"), s.deadband, s.expo, g) * 1000),
    pitch: Math.round(shape(pick("pitch"), s.deadband, s.expo, g) * 1000),
    roll: Math.round(shape(pick("roll"), s.deadband, s.expo, g) * 1000),
    buttons: 0,
  };
}

/* ---------- throttle arbitration ---------- */

/**
 * Which source drives the throttle. The other axes rest at 0 on every source, so "largest magnitude wins" is right
 * for them. The throttle is not: in ANGLE / ACRO it is the collective, and the sources rest at different places:
 * the touch stick stays where it was left (at the bottom on the ground), and the keyboard and a spring-loaded
 * gamepad stick rest at the centre. Merged by magnitude, the touch stick at the bottom would win over W or the
 * gamepad. So the throttle follows the source the pilot moved last:
 * - touch / gamepad: absolute positions; a source takes over when its value changes (beyond the noise threshold);
 * - keyboard, hold modes: W / S = climb / descend while held, centre (hold the height) when released;
 * - keyboard, ANGLE / ACRO: W / S move a collective that stays where it is left, at KEY_THR_RATE per second,
 *   starting from the throttle in use when the keyboard takes over (no jump).
 * reset(y): the screen moved the touch stick itself (mode change); the keyboard collective follows it.
 */
export const KEY_THR_RATE = 0.8; // per s: bottom to top in 2.5 s
const TOUCH_EPS = 0.02;
const PAD_EPS = 0.06; // gamepad sticks are noisy at rest

export type ThrSource = "touch" | "pad" | "key";

export class ThrottleArbiter {
  source: ThrSource = "touch";
  private lastTouch = NaN;
  private lastPad = NaN;
  private key = -1;
  private out = -1;

  reset(y: number) { this.key = y; this.out = y; this.lastTouch = NaN; this.source = "touch"; }

  /** Before step(): the gamepad that drives has just gone. The touch stick may lie at the bottom since the ground: the
   *  screen puts every source at rest (reset) instead of falling back on it. */
  padGone(pad: number | null) { return this.source === "pad" && pad === null; }

  /** touch, pad: -1..1 (pad null without a gamepad); keyDir: W - S; hold: ALT_HOLD / POS_HOLD; dt in s */
  step(touch: number, pad: number | null, keyDir: number, hold: boolean, dt: number): number {
    if (!Number.isNaN(this.lastTouch) && Math.abs(touch - this.lastTouch) > TOUCH_EPS) this.source = "touch";
    this.lastTouch = touch;
    if (pad === null) { this.lastPad = NaN; if (this.source === "pad") this.source = "touch"; }   // the screen resets it: padGone()
    else {
      if (!Number.isNaN(this.lastPad) && Math.abs(pad - this.lastPad) > PAD_EPS) this.source = "pad";
      this.lastPad = pad;
    }
    if (keyDir !== 0 && this.source !== "key") { this.source = "key"; this.key = this.out; }
    let v: number;
    if (this.source === "touch") v = touch;
    else if (this.source === "pad") v = pad ?? touch;
    else if (hold) v = keyDir;                      // momentary: climb / descend / hold
    else { this.key = Math.max(-1, Math.min(1, this.key + keyDir * KEY_THR_RATE * Math.max(0, Math.min(dt, 0.1)))); v = this.key; }
    this.out = v;
    return v;
  }
}

/* ---------- keyboard ---------- */

const down = new Set<string>();
let keyHandlers: Partial<Record<string, () => void>> = {};

function onKey(e: KeyboardEvent) {
  const tag = (e.target as HTMLElement)?.tagName;
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
  if (e.type === "keydown") {
    if (!down.has(e.code) && keyHandlers[e.code]) keyHandlers[e.code]!();
    down.add(e.code);
    if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space"].includes(e.code)) e.preventDefault();
  } else down.delete(e.code);
}

export function attachKeyboard(handlers: Partial<Record<string, () => void>>) {
  keyHandlers = handlers;
  addEventListener("keydown", onKey);
  addEventListener("keyup", onKey);
  const blur = () => down.clear();
  addEventListener("blur", blur);
  return () => {
    removeEventListener("keydown", onKey);
    removeEventListener("keyup", onKey);
    removeEventListener("blur", blur);
    down.clear();
    keyHandlers = {};
  };
}

/** Keyboard state: W/S throttle, A/D yaw, arrows pitch/roll (always Mode-independent). */
export function keyboardAxes(): Axes {
  const k = (c: string) => (down.has(c) ? 1 : 0);
  return {
    throttle: k("KeyW") - k("KeyS"),
    yaw: k("KeyD") - k("KeyA"),
    pitch: k("ArrowUp") - k("ArrowDown"),
    roll: k("ArrowRight") - k("ArrowLeft"),
  };
}

/* ---------- gamepad (standard mapping: axes 0/1 left stick, 2/3 right stick, y down) ---------- */

export function gamepad(): { name: string; left: { x: number; y: number }; right: { x: number; y: number } } | null {
  const pads = typeof navigator !== "undefined" && navigator.getGamepads ? navigator.getGamepads() : [];
  const p = Array.from(pads).find((x) => x && x.connected && x.axes.length >= 4);
  if (!p) return null;
  return { name: p.id.replace(/\(.*\)/, "").trim(), left: { x: p.axes[0], y: -p.axes[1] }, right: { x: p.axes[2], y: -p.axes[3] } };
}
