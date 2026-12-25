/**
 * Is the app in front of the pilot? One small interface over what the platform says (HANDOVER_INDOOR.md, A2).
 *
 *  - background: nobody sees the app, and the system may stop the page at any moment;
 *  - inactive: something else has the screen or the touches (control centre, notification shade, full-screen call; window
 *    `blur`), often only for a moment. On the way to the background (home gesture, lock button) this usually comes first;
 *  - active.
 *
 * The two systems name these moments differently. The App plugin reports:
 *
 *              inactive                                    background
 *  iOS         appStateChange false (willResignActive)     pause (didEnterBackground)
 *  Android     pause (onPause)                             appStateChange false (onStop)
 */
import { App } from "@capacitor/app";
import { Capacitor } from "@capacitor/core";

export type AppState = "active" | "inactive" | "background";
/** Tells every change, returns the function that stops it. The same state may be told more than once. */
export type AppLife = (tell: (s: AppState) => void) => () => void;

type Hook = [EventTarget, string, () => void];
const listen = (hooks: Hook[]) => {
  hooks.forEach(([target, type, fn]) => target.addEventListener(type, fn));
  return () => hooks.forEach(([target, type, fn]) => target.removeEventListener(type, fn));
};

/** What every page can hear */
const pageHooks = (tell: (s: AppState) => void): Hook[] => {
  const hidden = () => document.visibilityState === "hidden";
  const active = () => { if (!hidden()) tell("active"); };
  return [
    [document, "visibilitychange", () => tell(hidden() ? "background" : "active")],
    [window, "pagehide", () => tell("background")], [window, "pageshow", active],
    [window, "blur", () => tell("inactive")], [window, "focus", active], [window, "pointerdown", active],
  ];
};

/** Browser. `pause` and `resume` come from the Capacitor shells, if the App plugin is missing there. */
export const webLife: AppLife = (tell) => listen([
  ...pageHooks(tell),
  [document, "pause", () => tell("background")],
  [document, "resume", () => { if (document.visibilityState !== "hidden") tell("active"); }],
]);

/** the part of the App plugin that is needed here */
export interface AppEvents {
  addListener(event: "appStateChange", fn: (s: { isActive: boolean }) => void): Promise<{ remove(): Promise<void> }>;
  addListener(event: "pause", fn: () => void): Promise<{ remove(): Promise<void> }>;
}

/** iOS and Android. The page events stay: they are the only sign of the Android notification shade (loss of the focus). */
export const nativeLife = (app: AppEvents, platform: string): AppLife => (tell) => {
  const [stateLost, paused]: AppState[] = platform === "ios" ? ["inactive", "background"] : ["background", "inactive"];
  const handles = [
    app.addListener("appStateChange", ({ isActive }) => tell(isActive ? "active" : stateLost)),
    app.addListener("pause", () => tell(paused)),
  ];
  const stop = listen(pageHooks(tell));
  return () => {
    stop();
    handles.forEach((h) => void h.then((l) => l.remove()).catch(() => undefined));
  };
};

export const appLife = (): AppLife =>
  Capacitor.isNativePlatform() && Capacitor.isPluginAvailable("App") ? nativeLife(App, Capacitor.getPlatform()) : webLife;
