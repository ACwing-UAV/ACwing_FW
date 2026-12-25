/**
 * Battery of the phone or computer. Native apps: the Device plugin, read every POLL_MS (it sends no events). Browser:
 * Battery Status API, in Chrome and Edge; Safari and Firefox do not tell (null), and the pilot looks at it himself.
 */
import { Capacitor } from "@capacitor/core";
import { Device } from "@capacitor/device";

export interface PhoneBattery { pct: number; charging: boolean }
/** Calls `tell` now and at every change; null = not known. */
export type BatterySource = (tell: (b: PhoneBattery | null) => void) => void;

export const POLL_MS = 10_000;

/** the part of the Device plugin that is needed here */
export interface DeviceBattery { getBatteryInfo(): Promise<{ batteryLevel?: number; isCharging?: boolean }> }

/** The iOS simulator answers -1. After an error the last value stays: one lost answer must not lock the arming. */
export const deviceSource = (device: DeviceBattery): BatterySource => (tell) => {
  const read = () => device.getBatteryInfo().then(({ batteryLevel: level, isCharging }) =>
    tell(level === undefined || level < 0 ? null : { pct: Math.round(level * 100), charging: !!isCharging }),
  ).catch(() => undefined);
  void read();
  setInterval(read, POLL_MS);
};

interface BatteryManager extends EventTarget { level: number; charging: boolean }

const webSource: BatterySource = (tell) => {
  const nav = navigator as Navigator & { getBattery?: () => Promise<BatteryManager> };
  nav.getBattery?.().then((b) => {
    const read = () => tell({ pct: Math.round(b.level * 100), charging: b.charging });
    b.addEventListener("levelchange", read);
    b.addEventListener("chargingchange", read);
    read();
  }).catch(() => undefined);
};

const source = (): BatterySource =>
  Capacitor.isNativePlatform() && Capacitor.isPluginAvailable("Device") ? deviceSource(Device) : webSource;

let now: PhoneBattery | null = null;
let started = false;
const listeners = new Set<() => void>();

function tell(next: PhoneBattery | null) {
  if (next?.pct === now?.pct && next?.charging === now?.charging) return;
  now = next;
  listeners.forEach((l) => l());
}

export const phoneBattery = {
  subscribe(fn: () => void) {
    listeners.add(fn);
    if (!started) { started = true; source()(tell); }
    return () => { listeners.delete(fn); };
  },
  getSnapshot: () => now,
};
