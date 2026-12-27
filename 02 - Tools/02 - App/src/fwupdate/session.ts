/**
 * The firmware update under way, kept outside React: it goes on when the user leaves the screen. Send, check, restart,
 * then wait until the new firmware runs and has confirmed itself. A cut link is waited for, in every step.
 */
import { drone } from "../link/drone";
import { FT, FwPhase } from "../protocol/ids";
import { Cmd } from "../protocol/commands";
import { ScreenKeeper, screenBackend } from "../preflight/screenKeeper";
import { FwClient, FwError } from "./client";
import { parseImage, type FwImage } from "./image";
import { BleLink, UsbLink, type FwLink } from "./links";

export type FwState =
  | { step: "idle" }
  /** part 0..1; waiting = the link is gone, it goes on when it comes back */
  | { step: "erase" | "send" | "check"; part: number; waiting: boolean; leftS: number | null }
  | { step: "restart" | "confirm" }
  | { step: "done"; version: string }
  | { step: "failed"; error: FwError; restarted: boolean };

export interface FwSessionState {
  file: { name: string; image: FwImage } | null;
  fileError: FwError | null;
  run: FwState;
}

/** for the tests */
export const fwTimes = {
  /** without any progress the transfer ends (the drone gives up after 2 minutes too) */
  stuckMs: 90_000,
  /** exchange of the two images, start, Bluetooth bridge loaded again, then 60 s of trial */
  restartMs: 240_000,
  retryMs: 1000,
};

let s: FwSessionState = { file: null, fileError: null, run: { step: "idle" } };
const listeners = new Set<() => void>();
const set = (patch: Partial<FwSessionState>) => {
  s = { ...s, ...patch };
  listeners.forEach((l) => l());
};
let abort: AbortController | null = null;
const keeper = new ScreenKeeper(screenBackend);
const screenOn = (on: boolean) => { if (typeof document !== "undefined") keeper.want(on); };
const wait = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));
const asFwError = (e: unknown) => (e instanceof FwError ? e : new FwError("offline"));

export const running = (r: FwState) => r.step !== "idle" && r.step !== "done" && r.step !== "failed";

export const fwSession = {
  subscribe(fn: () => void) {
    listeners.add(fn);
    return () => void listeners.delete(fn);
  },
  get: () => s,

  load(name: string, bytes: Uint8Array) {
    if (running(s.run)) return;
    try {
      set({ file: { name, image: parseImage(bytes) }, fileError: null, run: { step: "idle" } });
    } catch (e) {
      set({ file: null, fileError: asFwError(e), run: { step: "idle" } });
    }
  },

  async overBluetooth() {
    await start(new BleLink());
  },

  /** throws LinkError if the port is not chosen or does not open */
  async overUsb(sim = false) {
    if (!s.file || running(s.run)) return;
    const link = new UsbLink(sim);
    await link.pick();
    await start(link);
  },

  /** possible until the restart */
  cancel() {
    abort?.abort();
  },

  close() {
    if (!running(s.run)) set({ file: null, fileError: null, run: { step: "idle" } });
  },
};

async function start(link: FwLink) {
  if (!s.file || running(s.run)) return;
  const image = s.file.image;
  abort = new AbortController();
  let restarted = false;
  set({ run: { step: "erase", part: 0, waiting: false, leftS: null } });
  screenOn(true);
  try {
    await transfer(link, image, abort.signal);
    restarted = true;
    set({ run: { step: "restart" } });
    await confirmation(link, image);
    set({ run: { step: "done", version: image.version } });
    askCaps();
  } catch (e) {
    const error = asFwError(e);
    set({ run: error.kind === "cancelled" ? { step: "idle" } : { step: "failed", error, restarted } });
  } finally {
    abort = null;
    screenOn(false);
    await link.close();
  }
}

/** the whole image on the drone, over as many connections as it takes, and the order to restart */
async function transfer(link: FwLink, image: FwImage, signal: AbortSignal) {
  let best = -1, movedAt = Date.now(), t0 = 0, from = 0;
  for (;;) {
    link.patience(fwTimes.stuckMs);
    try {
      const port = await link.ready();
      t0 = 0;
      const client = new FwClient(port);
      await client.send(image, (step, part) => {
        if (step === "send" && !t0) { t0 = Date.now(); from = part; }
        const progress = step === "erase" ? part : step === "send" ? 1 + part : 2;
        if (progress > best) { best = progress; movedAt = Date.now(); }
        const s1 = (Date.now() - t0) / 1000;
        const leftS = step === "send" && s1 > 1 && part > from ? ((1 - part) * s1) / (part - from) : null;
        set({ run: { step, part, waiting: false, leftS } });
      }, signal);
      link.patience(fwTimes.restartMs);
      await client.apply();
      return;
    } catch (e) {
      const error = asFwError(e);
      if (signal.aborted) throw new FwError("cancelled");
      if (!error.passing || Date.now() - movedAt > fwTimes.stuckMs) throw error;
      const r = s.run;
      if (r.step === "erase" || r.step === "send" || r.step === "check") set({ run: { ...r, waiting: true, leftS: null } });
      await wait(fwTimes.retryMs);
    }
  }
}

/** the drone comes back with the new firmware, which then confirms itself */
async function confirmation(link: FwLink, image: FwImage) {
  const end = Date.now() + fwTimes.restartMs;
  let seen = false;
  while (Date.now() < end) {
    await wait(fwTimes.retryMs);
    try {
      const m = await new FwClient(await link.ready()).info();
      if (m.run === image.id) {
        if (m.confirmed) return;
        if (!seen) set({ run: { step: "confirm" } });
        seen = true;
      } else if (m.phase !== FwPhase.RESTARTING) {
        throw new FwError(seen ? "wentBack" : "notStarted");
      }
    } catch (e) {
      if (!asFwError(e).passing) throw e;
    }
  }
  throw new FwError(seen ? "unconfirmed" : "noReturn");
}

/** the version on the screens: a bridge that kept the link up hides the restart */
function askCaps() {
  try {
    drone.sendRaw((seq) => Cmd.request(seq, FT.CAPS));
  } catch { /* not connected over Bluetooth */ }
}
