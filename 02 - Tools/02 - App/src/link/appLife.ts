/**
 * Is the app in front of the pilot? One small interface over what the platform says (HANDOVER_INDOOR.md, A2).
 *
 *  - background: the page is hidden or goes away: `visibilitychange`, `pagehide`, and the `pause` event that the iOS
 *    shell of Capacitor sends to the document without any plugin;
 *  - inactive: still on the screen, but something else has the touches: window `blur`;
 *  - active: `visibilitychange`, `pageshow`, `focus`, `resume` (iOS shell), and a touch.
 *
 * Missing: the native state. A call banner or the control centre on iOS (willResignActive) and Android's onPause may
 * not cause a `blur` in the web view. `@capacitor/app` (event appStateChange) reports them: it becomes another AppLife
 * here, and flightGuard.ts does not change.
 */
export type AppState = "active" | "inactive" | "background";
/** Tells every change, returns the function that stops it. The same state may be told more than once. */
export type AppLife = (tell: (s: AppState) => void) => () => void;

export const webLife: AppLife = (tell) => {
  const hidden = () => document.visibilityState === "hidden";
  const active = () => { if (!hidden()) tell("active"); };
  const inactive = () => tell("inactive");
  const background = () => tell("background");
  const visibility = () => tell(hidden() ? "background" : "active");
  const on: [EventTarget, string, () => void][] = [
    [document, "visibilitychange", visibility], [document, "pause", background], [document, "resume", active],
    [window, "pagehide", background], [window, "pageshow", active], [window, "blur", inactive], [window, "focus", active], [window, "pointerdown", active],
  ];
  on.forEach(([target, type, fn]) => target.addEventListener(type, fn));
  return () => on.forEach(([target, type, fn]) => target.removeEventListener(type, fn));
};
