import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import type { MapProvider } from "./provider";
import { openFreeMap } from "./provider";
import { AREA_MAX_TILES, Tiles } from "./tiles";

const FIELD = { w: 9.0, e: 9.03, s: 45.0, n: 45.02 };
const NEXT = { w: 9.02, e: 9.06, s: 45.0, n: 45.02 };
let asked: string[], online: boolean, failAt: number;
const provider: MapProvider = { name: "test", maxZoom: 14, credits: [], template: async () => {
  if (!online) throw new Error("offline");
  return "https://maps.test/{z}/{x}/{y}";
} };

beforeEach(() => {
  asked = []; online = true; failAt = Infinity;
  vi.stubGlobal("fetch", async (url: string) => {
    if (!online) throw new TypeError("offline");
    asked.push(url);
    if (asked.length >= failAt) return { ok: false, status: 503 };
    return { ok: true, arrayBuffer: async () => new TextEncoder().encode(url).buffer };
  });
});
afterEach(() => vi.unstubAllGlobals());

const never = () => new AbortController().signal;
const parse = (u: string) => { const [z, x, y] = u.split("/").slice(-3).map(Number); return { z, x, y }; };

describe("saved areas", () => {
  it("every tile of a saved area is there without a network, the others are not", async () => {
    const T = new Tiles(provider), steps: number[] = [];
    const a = await T.save(FIELD, (d, n) => steps.push(d / n), never());
    expect(a.tiles).toBe(asked.length);
    expect(steps[steps.length - 1]).toBe(1);
    const all = asked.map(parse);
    online = false;
    for (const t of all) expect((await T.get(t)).byteLength).toBeGreaterThan(0);
    await expect(T.get({ z: 14, x: 0, y: 0 })).rejects.toThrow();
  });
  it("a failed download leaves nothing, and keeps the area next to it whole", async () => {
    const T = new Tiles(provider);
    await T.save(FIELD, () => undefined, never(), "field");
    const field = asked.map(parse);
    failAt = asked.length + 6;
    await expect(T.save(NEXT, () => undefined, never(), "next")).rejects.toThrow("503");
    const tried = asked.slice(field.length).map(parse).filter((t) => !field.some((f) => f.z === t.z && f.x === t.x && f.y === t.y));
    expect(tried.length).toBeGreaterThan(0);
    expect((await T.store.areas()).map((a) => a.id)).toEqual(["field"]);
    online = false;
    for (const t of field) await T.get(t);
    for (const t of tried) await expect(T.get(t)).rejects.toThrow();
  });
  it("a renewal that fails keeps the old area", async () => {
    const T = new Tiles(provider);
    await T.save(FIELD, () => undefined, never(), "field");
    const field = asked.map(parse);
    failAt = asked.length + 3;
    await expect(T.save(FIELD, () => undefined, never(), "field")).rejects.toThrow();
    online = false;
    for (const t of field) await T.get(t);
    expect(await T.store.areas()).toHaveLength(1);
  });
  it("cancel stops the download", async () => {
    const T = new Tiles(provider), c = new AbortController();
    await expect(T.save(FIELD, (d) => { if (d === 2) c.abort(); }, c.signal)).rejects.toThrow();
    expect(await T.store.areas()).toEqual([]);
  });
  it("deleting one of two areas keeps the tiles they share", async () => {
    const T = new Tiles(provider);
    const a = await T.save(FIELD, () => undefined, never(), "a");
    const n = asked.length;
    await T.save(NEXT, () => undefined, never(), "b");
    const second = asked.slice(n).map(parse);
    await T.remove(a);
    online = false;
    for (const t of second) await T.get(t);
  });
  it("refuses an area that is too large before it asks anything", async () => {
    const T = new Tiles(provider), italy = { w: 7, e: 18, s: 37, n: 47 };
    expect(T.fits(italy)).toBe(false);
    expect(T.fits(FIELD)).toBe(true);
    await expect(T.save(italy, () => undefined, never())).rejects.toThrow();
    expect(asked).toEqual([]);
    expect(AREA_MAX_TILES).toBeLessThan(100);
  });
  it("asks for the address again when the first time there was no network", async () => {
    const T = new Tiles(provider), t = { z: 14, x: 1, y: 1 };
    online = false;
    await expect(T.get(t)).rejects.toThrow();
    online = true;
    await T.get(t);
  });
});

it("OpenFreeMap: an answer without tiles is an error", async () => {
  vi.stubGlobal("fetch", async () => ({ ok: true, json: async () => ({ tiles: ["javascript:x"] }) }));
  await expect(openFreeMap.template()).rejects.toThrow();
});
