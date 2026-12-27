/**
 * The published firmware releases (ADR 0025): the list on the documentation site, the newest one for this drone, and a
 * copy kept on this device, to install it where there is no network. Nothing is sent: two files are read from GitHub.
 * The list is not trusted: the drone checks the signature of what it receives.
 */
import type { DroneState } from "../link/drone";
import { fwAtLeast } from "../link/fwVersion";
import { SIM_BOARD, demoImage } from "../sim/simFirmware";

const SITE = "https://acwing-uav.github.io/ACwing_FW/releases/";
const KEY = "acwing.pilot.releases.v1";
const KEPT = "acwing.pilot.firmware.v1";
/** not more often than this, unless the user asks */
const EVERY_MS = 3600_000;

export interface Release {
  version: string;
  file: string;
  size: number;
  sha256: string;
  date: string;
  /** what changes: the page of the release */
  page: string;
}
type Boards = Record<string, Release[]>;

export interface ReleasesState {
  /** by board revision, newest first */
  boards: Boards;
  /** last answer of the site, 0 = never */
  at: number;
  /** revision of the last drone seen: to look for a release without it */
  hw: string | null;
  busy: "check" | "download" | null;
  error: "offline" | "damaged" | null;
  /** the file on this device */
  kept: string | null;
}

const simRelease: Release = { version: "0.99.0", file: "demo.signed.bin", size: 240_000, sha256: "", date: "2027-01-01", page: "" };

const parts = (v: string) => v.split(".").map(Number);
const isRelease = (r: Partial<Release> | null): r is Release =>
  !!r && /^\d+\.\d+\.\d+$/.test(String(r.version)) && /^[\w.-]+\.signed\.bin$/.test(String(r.file)) && /^[0-9a-f]{64}$/.test(String(r.sha256))
  && typeof r.size === "number" && typeof r.date === "string" && /^https:\/\/github\.com\//.test(String(r.page));

/** null: not a list that this app understands */
export function parseManifest(m: unknown): Boards | null {
  const { schema, fc } = (m ?? {}) as { schema?: number; fc?: Record<string, unknown> };
  if (schema !== 1 || !fc || typeof fc !== "object") return null;
  const out: Boards = {};
  for (const [hw, list] of Object.entries(fc)) {
    if (!Array.isArray(list)) return null;
    out[hw] = list.filter(isRelease).sort((a, b) => (fwAtLeast(parts(a.version), parts(b.version)) ? -1 : 1));
  }
  return out;
}

const read = (key: string) => {
  try {
    return JSON.parse(localStorage.getItem(key) ?? "null");
  } catch {
    return null;
  }
};
const write = (key: string, v: unknown) => {
  try {
    localStorage.setItem(key, JSON.stringify(v));
    return true;
  } catch {
    return false;
  }
};
const toText = (b: Uint8Array) => {
  let s = "";
  for (let i = 0; i < b.length; i += 8192) s += String.fromCharCode(...b.subarray(i, i + 8192));
  return btoa(s);
};
const toBytes = (s: string) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));

async function sha256(b: Uint8Array) {
  if (!globalThis.crypto?.subtle) return null;           // a page without https: the drone checks the file anyway
  const h = new Uint8Array(await crypto.subtle.digest("SHA-256", b as BufferSource));
  return Array.from(h, (x) => x.toString(16).padStart(2, "0")).join("");
}

function load(): ReleasesState {
  const saved = read(KEY) as { boards?: unknown; at?: number; hw?: string } | null;
  return {
    boards: parseManifest({ schema: 1, fc: saved?.boards }) ?? {}, at: Number(saved?.at) || 0, hw: saved?.hw ?? null,
    busy: null, error: null, kept: (read(KEPT) as { file?: string } | null)?.file ?? null,
  };
}

let s = load();
const listeners = new Set<() => void>();
const set = (patch: Partial<ReleasesState>) => {
  s = { ...s, ...patch };
  listeners.forEach((l) => l());
};
const save = () => write(KEY, { boards: s.boards, at: s.at, hw: s.hw });

export const releases = {
  get: () => s,
  subscribe(fn: () => void) {
    listeners.add(fn);
    return () => void listeners.delete(fn);
  },

  async check(asked = false) {
    if (s.busy || (!asked && Math.abs(Date.now() - s.at) < EVERY_MS)) return;
    set({ busy: "check", error: null });
    try {
      const r = await fetch(SITE + "manifest.json", { cache: "no-cache", signal: AbortSignal.timeout(10_000) });
      const boards = r.ok ? parseManifest(await r.json()) : null;
      if (!boards) throw new Error("no list");
      set({ boards, at: Date.now() });
      save();
    } catch {
      if (asked) set({ error: "offline" });              // by itself: in silence, the last list stays
    } finally {
      set({ busy: null });
    }
  },

  /** the file, from this device if it is here. null: error() says why */
  async download(rel: Release): Promise<Uint8Array | null> {
    if (rel === simRelease) return demoImage([0, 99, 0], 240_000, SIM_BOARD);
    if (s.busy) return null;
    set({ busy: "download", error: null });
    try {
      const old = read(KEPT) as { file: string; data: string } | null;
      if (old?.file === rel.file) {
        const b = toBytes(old.data);
        if (await good(b, rel)) return b;
      }
      const r = await fetch(SITE + rel.file, { signal: AbortSignal.timeout(60_000) });
      if (!r.ok) throw new Error(String(r.status));
      const b = new Uint8Array(await r.arrayBuffer());
      if (!(await good(b, rel))) {
        set({ error: "damaged" });
        return null;
      }
      if (write(KEPT, { file: rel.file, data: toText(b) })) set({ kept: rel.file });
      return b;
    } catch {
      set({ error: "offline" });
      return null;
    } finally {
      set({ busy: null });
    }
  },

  /** at the start of the app and at every connection */
  watch(drone: { subscribe(fn: () => void): () => void; getSnapshot(): DroneState }) {
    void releases.check();
    let seen: unknown = null;
    return drone.subscribe(() => {
      const d = drone.getSnapshot();
      if (!d.caps || d.caps === seen) return;
      seen = d.caps;
      if (s.error) set({ error: null });                 // it was about another drone
      if (d.transport === "sim") return;
      if (d.caps.hwRev !== s.hw) { set({ hw: d.caps.hwRev }); save(); }
      void releases.check();
    });
  },
};

const good = async (b: Uint8Array, rel: Release) => b.length === rel.size && [rel.sha256, null].includes(await sha256(b));

/** newest first, for the connected drone or for the last one seen */
export function releasesFor(d: DroneState, r: ReleasesState): Release[] {
  if (d.transport === "sim" && d.caps) return [simRelease];
  const only = Object.keys(r.boards).length === 1 ? Object.keys(r.boards)[0] : null;
  return r.boards[d.caps?.hwRev ?? r.hw ?? only ?? ""] ?? [];
}

/** the release to offer: newer than the firmware on the connected drone */
export function newRelease(d: DroneState, r: ReleasesState): Release | null {
  const [first] = d.caps ? releasesFor(d, r) : [];
  return first && !fwAtLeast(d.caps!.fw, parts(first.version)) ? first : null;
}
