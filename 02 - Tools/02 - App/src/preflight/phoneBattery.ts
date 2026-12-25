/** Battery of the phone or computer. The page can read it in Chrome, Edge and the Android app; Safari, Firefox and the
 *  iOS web view do not tell (null): the native value would need @capacitor/device. */
export interface PhoneBattery { pct: number; charging: boolean }

interface BatteryManager extends EventTarget { level: number; charging: boolean }

let now: PhoneBattery | null = null;
let started = false;
const listeners = new Set<() => void>();

function start() {
  if (started) return;
  started = true;
  const nav = navigator as Navigator & { getBattery?: () => Promise<BatteryManager> };
  nav.getBattery?.().then((b) => {
    const read = () => {
      now = { pct: Math.round(b.level * 100), charging: b.charging };
      listeners.forEach((l) => l());
    };
    b.addEventListener("levelchange", read);
    b.addEventListener("chargingchange", read);
    read();
  }).catch(() => undefined);
}

export const phoneBattery = {
  subscribe(fn: () => void) {
    start();
    listeners.add(fn);
    return () => { listeners.delete(fn); };
  },
  getSnapshot: () => now,
};
