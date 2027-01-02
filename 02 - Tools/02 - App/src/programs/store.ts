/** The programs of the user, on this device. Every change is saved at once: there is no "Save" to forget. */
import { EMPTY } from "./examples";
import type { Program } from "./program";

export interface Saved { id: string; name: string; program: Program }
export interface Shelf { open: string | null; list: Saved[] }

const KEY = "acwing.pilot.programs.v1";
export const NAME_MAX = 40;

function load(): Shelf {
  try {
    const v = JSON.parse(localStorage.getItem(KEY) ?? "null");
    if (v && Array.isArray(v.list)) {
      const list = (v.list as Saved[]).filter((x) => x && typeof x.id === "string" && typeof x.name === "string" && x.program && typeof x.program === "object");
      return { open: list.some((x) => x.id === v.open) ? v.open : list[0]?.id ?? null, list };
    }
  } catch { /* no storage, or damaged: start again */ }
  return { open: null, list: [] };
}

let shelf: Shelf | null = null;
/** the storage refused the last change: it lives until the app is closed */
let kept = true;
const listeners = new Set<() => void>();
const now = () => (shelf ??= load());
function put(next: Shelf) {
  shelf = next;
  try { localStorage.setItem(KEY, JSON.stringify(next)); kept = true; } catch { kept = false; }
  listeners.forEach((l) => l());
}

let count = 0;
export const programs = {
  subscribe: (fn: () => void) => { listeners.add(fn); return () => { listeners.delete(fn); }; },
  get: now,
  get kept() { return kept; },
  get opened(): Saved | null { const s = now(); return s.list.find((x) => x.id === s.open) ?? null; },
  add(name: string, program: Program = EMPTY): Saved {
    const s: Saved = { id: `${Date.now().toString(36)}-${++count}`, name: name.slice(0, NAME_MAX), program };
    put({ open: s.id, list: [s, ...now().list] });
    return s;
  },
  open(id: string) { put({ ...now(), open: id }); },
  change(id: string, patch: Partial<Omit<Saved, "id">>) { put({ ...now(), list: now().list.map((x) => (x.id === id ? { ...x, ...patch } : x)) }); },
  remove(id: string) { const s = now(), list = s.list.filter((x) => x.id !== id); put({ list, open: s.open === id ? list[0]?.id ?? null : s.open }); },
  /** tests: read the storage again */
  forget() { shelf = null; },
};
