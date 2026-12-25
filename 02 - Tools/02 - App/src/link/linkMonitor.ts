/** Measures the link of the running session (linkQuality.ts), whatever page is open. */
import { useSyncExternalStore } from "react";
import { FT } from "../protocol/ids";
import { drone } from "./drone";
import { LinkQuality, type LinkReading } from "./linkQuality";

const EVERY_MS = 200;
const quality = new LinkQuality();
const listeners = new Set<() => void>();
let reading: LinkReading | null = null;

drone.onFrame((type) => { if (type === FT.FLIGHT) quality.frame(); });

function update() {
  if (drone.getSnapshot().link === "idle") quality.reset();
  reading = quality.read();
  listeners.forEach((l) => l());
}

let timer: ReturnType<typeof setInterval> | undefined;
export const linkMonitor = {
  subscribe(fn: () => void) {
    listeners.add(fn);
    timer ??= setInterval(update, EVERY_MS);
    return () => {
      listeners.delete(fn);
      if (!listeners.size) { clearInterval(timer); timer = undefined; }
    };
  },
  getSnapshot: () => reading,
};
export const useLinkReading = () => useSyncExternalStore(linkMonitor.subscribe, linkMonitor.getSnapshot);
