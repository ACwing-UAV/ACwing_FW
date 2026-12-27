/**
 * Keeps the screen on (HANDOVER_INDOOR.md, A1). A phone that locks in flight takes the controls away.
 *
 *  - native app: the KeepAwake plugin (@capacitor-community/keep-awake), called through the Capacitor bridge;
 *  - browser: Screen Wake Lock API. The browser takes the lock back whenever the page is hidden, and may do so to save
 *    battery: it is asked for again as soon as the page is visible;
 *  - neither: "unsupported" (Bluefy and other iOS browsers with Web Bluetooth). Nothing in a page can replace it.
 */
import { Capacitor, registerPlugin } from "@capacitor/core";

/** off: not wanted. asking: no answer yet, or the page is hidden. refused: asked and not given. */
export type ScreenState = "off" | "asking" | "on" | "refused" | "unsupported";

export interface ScreenBackend {
  /** resolves when the screen stays on; `lost` is called if the system takes it back */
  on(lost: () => void): Promise<void>;
  off(): Promise<void>;
}

const nativeBackend = (): ScreenBackend | null => {
  if (!Capacitor.isNativePlatform() || !Capacitor.isPluginAvailable("KeepAwake")) return null;
  const plugin = registerPlugin<{ keepAwake(): Promise<void>; allowSleep(): Promise<void> }>("KeepAwake");
  return { on: () => plugin.keepAwake(), off: () => plugin.allowSleep() };
};

const webBackend = (): ScreenBackend | null => {
  if (typeof navigator === "undefined" || !("wakeLock" in navigator) || !navigator.wakeLock) return null;
  let lock: WakeLockSentinel | null = null;
  return {
    async on(lost) {
      const l = await navigator.wakeLock.request("screen");
      lock = l;
      l.addEventListener("release", () => { if (lock === l) { lock = null; lost(); } });
    },
    async off() {
      const l = lock;
      lock = null;                                       // released by us: not "lost"
      await l?.release();
    },
  };
};

/** taken back sooner than this while the page is visible: the system does not want it, do not ask in a loop */
const SHORT_MS = 1000;

const visible = () => document.visibilityState !== "hidden";

export class ScreenKeeper {
  private state: ScreenState = "off";
  private wanted = false;
  private backend: ScreenBackend | null = null;
  private listeners = new Set<() => void>();
  private turn = 0;
  private givenAt = 0;

  constructor(private find: () => ScreenBackend | null) {}

  subscribe = (fn: () => void) => {
    this.listeners.add(fn);
    return () => { this.listeners.delete(fn); };
  };
  getSnapshot = () => this.state;

  want(on: boolean) {
    if (on === this.wanted) return;
    this.wanted = on;
    if (on) {
      document.addEventListener("visibilitychange", this.back);
      this.retry();
    } else {
      document.removeEventListener("visibilitychange", this.back);
      this.turn++;
      this.set("off");
      this.backend?.off().catch(() => undefined);
    }
  }

  /** asks (again), also on "Try again" */
  retry = () => {
    if (!this.wanted) return;
    this.backend ??= this.find();
    if (!this.backend) return this.set("unsupported");
    const turn = ++this.turn, backend = this.backend;
    this.set("asking");
    if (!visible()) return;
    backend.on(() => this.lost()).then(
      () => {
        if (turn === this.turn) { this.givenAt = Date.now(); this.set("on"); }
        else if (!this.wanted) backend.off().catch(() => undefined);     // given after it was no longer wanted
      },
      () => { if (turn === this.turn) this.set("refused"); },
    );
  };

  private back = () => { if (visible() && this.state !== "on") this.retry(); };
  private lost() {
    if (!this.wanted) return;
    if (visible() && Date.now() - this.givenAt < SHORT_MS) this.set("refused");
    else this.retry();
  }

  private set(s: ScreenState) {
    if (s === this.state) return;
    this.state = s;
    this.listeners.forEach((l) => l());
  }
}

export const screenBackend = () => nativeBackend() ?? webBackend();
export const screenKeeper = new ScreenKeeper(screenBackend);
