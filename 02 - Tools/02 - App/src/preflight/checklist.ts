/**
 * What the pilot has to clear before arming indoors (HANDOVER_INDOOR.md, A1, A7, A9). Pure: the values come in, the
 * list comes out; PreflightScreen.tsx shows it and ArmGate.tsx keeps the slide locked while something is missing.
 */
import type { PhoneBattery } from "./phoneBattery";
import type { ScreenState } from "./screenKeeper";
import type { LinkReading } from "../link/linkQuality";
import { BAD_MS, WEAK_MS, WINDOW_MS } from "../link/linkQuality";
import { CheckState } from "../protocol/ids";
import type { ChecksMsg } from "../protocol/messages";

/** phone battery, %: below OK a warning to accept, below MIN no arming, at LAND the app lands the drone */
export const BATT_OK = 20;
export const BATT_MIN = 10;
export const BATT_LAND = 5;

export type ItemId = "battery" | "screen" | "dnd" | "failsafe" | "app" | "drone" | "link";
/** ok. warn: may be accepted. fail: has to be solved. wait: not known yet. note: only a reminder. */
export type ItemState = "ok" | "warn" | "fail" | "wait" | "note";
export interface Item {
  id: ItemId;
  state: ItemState;
  /** a warning that the pilot has accepted */
  accepted: boolean;
  /** translation key under preflight.hint: what is found, and under preflight.todo: what to do about it */
  say: string;
  vars?: Record<string, string | number>;
}

export interface PreflightInput {
  battery: PhoneBattery | null;
  screen: ScreenState;
  /** the drone lands by itself without the link, whatever fsAppShort and fsAppLong say: they are not asked for */
  landsAlone: boolean;
  /** null = not received yet */
  fsShort: number | null;
  fsLong: number | null;
  native: boolean;
  checks: ChecksMsg | null;
  link: LinkReading | null;
  linkUp: boolean;
  accepted: ReadonlySet<ItemId>;
}

const LAND = 1;                                            // fsAppShort and fsAppLong
type Found = Omit<Item, "accepted">;

function battery(b: PhoneBattery | null): Found {
  if (!b) return { id: "battery", state: "warn", say: "batteryUnknown" };
  const vars = { pct: b.pct, min: BATT_MIN, ok: BATT_OK };
  if (b.pct < BATT_MIN) return { id: "battery", state: "fail", say: "batteryFail", vars };
  return b.pct < BATT_OK ? { id: "battery", state: "warn", say: "batteryLow", vars } : { id: "battery", state: "ok", say: "batteryOk", vars };
}

function screen(s: ScreenState): Found {
  if (s === "on") return { id: "screen", state: "ok", say: "screenOk" };
  if (s === "refused") return { id: "screen", state: "fail", say: "screenRefused" };
  if (s === "unsupported") return { id: "screen", state: "fail", say: "screenUnsupported" };
  return { id: "screen", state: "wait", say: "screenWait" };
}

function failsafe(short: number | null, long: number | null): Found {
  if (short === null || long === null) return { id: "failsafe", state: "wait", say: "reading" };
  if (short !== LAND) return { id: "failsafe", state: "fail", say: "failsafeShort" };
  return long === LAND ? { id: "failsafe", state: "ok", say: "failsafeOk" } : { id: "failsafe", state: "fail", say: "failsafeLong" };
}

function droneChecks(c: ChecksMsg | null): Found {
  if (!c) return { id: "drone", state: "wait", say: "reading" };
  if (!c.ready) return { id: "drone", state: "fail", say: "droneFail" };
  const n = c.items.filter((x) => x.state === CheckState.WARN).length;
  return { id: "drone", state: "ok", say: n ? "droneWarn" : "droneOk", vars: { n } };
}

function link(r: LinkReading | null, up: boolean): Found {
  if (!up) return { id: "link", state: "fail", say: "linkDown" };
  if (r && r.gapMs > WEAK_MS) return { id: "link", state: "fail", say: "linkGap" };
  const s = Math.floor((r?.measuredMs ?? 0) / 1000);
  return r && r.measuredMs >= WINDOW_MS ? { id: "link", state: "ok", say: "linkOk" } : { id: "link", state: "wait", say: "linkRun", vars: { s } };
}

export function preflight(i: PreflightInput): Item[] {
  const found: Found[] = [
    battery(i.battery), screen(i.screen), { id: "dnd", state: "note", say: "dnd" }, ...(i.landsAlone ? [] : [failsafe(i.fsShort, i.fsLong)]),
    i.native ? { id: "app", state: "ok", say: "appOk" } : { id: "app", state: "warn", say: "appBrowser" },
    droneChecks(i.checks), link(i.link, i.linkUp),
  ];
  return found.map((f) => ({ ...f, accepted: f.state === "warn" && i.accepted.has(f.id) }));
}

export const counted = (i: Item) => i.state !== "note";
export const cleared = (i: Item) => i.state === "ok" || i.state === "note" || i.accepted;
/** what still keeps the drone from being armed: what the pilot can solve first, what only takes time last */
export const missing = (items: Item[]) =>
  items.filter((i) => !cleared(i)).sort((a, b) => Number(a.state === "wait") - Number(b.state === "wait"));

/** red only for a gap that is bad in flight too, orange for one that is only weak */
export const gapTone = (ms: number) => (ms > BAD_MS ? "crit" : ms > WEAK_MS ? "warn" : "ok");
/** drone checks that are OK, and how many there are (as on the connect page) */
export function checkCount(c: ChecksMsg | null) {
  const used = (c?.items ?? []).filter((x) => x.state !== CheckState.NA);
  return { ok: used.filter((x) => x.state === CheckState.OK).length, total: used.length };
}
