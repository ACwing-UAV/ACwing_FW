/** The live pre-flight list, for the pre-flight page and the cockpit. */
import { useSyncExternalStore } from "react";
import { Capacitor } from "@capacitor/core";
import { drone } from "../link/drone";
import { useLinkReading } from "../link/linkMonitor";
import { PARAM_BY_ID } from "../protocol/ids";
import { useDrone } from "../ui/hooks";
import { missing, preflight, type ItemId } from "./checklist";
import { phoneBattery } from "./phoneBattery";
import { screenKeeper } from "./screenKeeper";

/** Warnings accepted by the pilot, for this drone session. */
let accepted: ReadonlySet<ItemId> = new Set();
const listeners = new Set<() => void>();
const set = (next: ReadonlySet<ItemId>) => { accepted = next; listeners.forEach((l) => l()); };
export const acceptance = {
  accept: (id: ItemId) => set(new Set([...accepted, id])),
  clear: () => { if (accepted.size) set(new Set()); },
  subscribe: (fn: () => void) => { listeners.add(fn); return () => { listeners.delete(fn); }; },
  getSnapshot: () => accepted,
};

const idOf = (key: string) => Object.values(PARAM_BY_ID).find((p) => p.key === key)!.id;
const FS_SHORT = idOf("fsAppShort"), FS_LONG = idOf("fsAppLong");

/** both reactions to a lost link = land, stored in the drone */
export async function failsafeToLand() {
  await drone.setParam("fsAppShort", 1);
  await drone.setParam("fsAppLong", 1);
  await drone.saveParams();
}

export function usePreflight() {
  const s = useDrone();
  const link = useLinkReading();
  const items = preflight({
    battery: useSyncExternalStore(phoneBattery.subscribe, phoneBattery.getSnapshot),
    screen: useSyncExternalStore(screenKeeper.subscribe, screenKeeper.getSnapshot),
    landsAlone: drone.landsAlone,
    fsShort: s.params[FS_SHORT]?.value ?? null, fsLong: s.params[FS_LONG]?.value ?? null,
    native: Capacitor.isNativePlatform(), checks: s.checks, link, linkUp: s.link === "connected",
    accepted: useSyncExternalStore(acceptance.subscribe, acceptance.getSnapshot),
  });
  return { s, link, items, blockers: missing(items) };
}
