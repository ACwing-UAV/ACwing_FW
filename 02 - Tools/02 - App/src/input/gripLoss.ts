import type { AppLife } from "../link/appLife";

const EVENT = "acwing:griploss";

/** The same for what only a native shell knows: iOS and Android may cover the app without any event in the page. */
export const withGripLoss = (life: AppLife): AppLife => (tell) => life((s) => {
  tell(s);
  if (s !== "active") dispatchEvent(new Event(EVENT));
});

/**
 * The pilot may have lost touch with the screen without a pointerup: window without focus, page hidden, phone turned.
 * Sticks go to neutral and holds are cancelled then; the finger has to press again.
 */
export function onGripLoss(fn: () => void): () => void {
  const hidden = () => { if (document.visibilityState === "hidden") fn(); };
  addEventListener("blur", fn);
  addEventListener(EVENT, fn);
  addEventListener("pagehide", fn);
  addEventListener("orientationchange", fn);
  document.addEventListener("visibilitychange", hidden);
  return () => {
    removeEventListener("blur", fn);
    removeEventListener(EVENT, fn);
    removeEventListener("pagehide", fn);
    removeEventListener("orientationchange", fn);
    document.removeEventListener("visibilitychange", hidden);
  };
}
