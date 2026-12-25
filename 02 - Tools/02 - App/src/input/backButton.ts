/**
 * Back button and back gesture of Android. In flight it does nothing: a thumb that slides in from the edge must not
 * leave the cockpit. Otherwise one page back; from the connect page the app goes to the background, as Android apps do.
 */
import { App } from "@capacitor/app";
import { Capacitor } from "@capacitor/core";
import { drone } from "../link/drone";
import { ArmState } from "../protocol/ids";

/** the part of the App plugin that is needed here */
export interface BackEvents {
  addListener(event: "backButton", fn: () => void): Promise<{ remove(): Promise<void> }>;
  minimizeApp(): Promise<void>;
}

const flying = () => {
  const s = drone.getSnapshot();
  return s.link !== "idle" && s.flight?.arm === ArmState.ARMED;
};
const atHome = () => /^(#\/?)?(connect)?$/.test(location.hash);

export function onBack(app: BackEvents) {
  if (flying()) return;
  if (atHome()) void app.minimizeApp().catch(() => undefined);
  else history.back();
}

const onAndroid = () => Capacitor.getPlatform() === "android" && Capacitor.isPluginAvailable("App");

export function attachBackButton(app: BackEvents | null = onAndroid() ? App : null): () => void {
  if (!app) return () => undefined;
  const handle = app.addListener("backButton", () => onBack(app));
  return () => void handle.then((l) => l.remove()).catch(() => undefined);
}
