import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { createHash } from "node:crypto";
import type { DroneState } from "../link/drone";
import { demoImage } from "../sim/simFirmware";
import { parseImage } from "./image";

const sha = (b: Uint8Array) => createHash("sha256").update(b).digest("hex");
const rel = (version: string, data: Uint8Array = new Uint8Array(4), more = {}) =>
  ({ version, file: `ACwing-FC-fc_a-${version}.signed.bin`, size: data.length, sha256: sha(data), date: "2027-01-02", page: "https://github.com/x", ...more });
const drone = (fw: number[] | null, hwRev = "A", transport = "ble") => ({ transport, caps: fw && { fw, hwRev } }) as unknown as DroneState;

let site: Record<string, unknown>, asked: string[], saved: Map<string, string>;
/** the module as after a start of the app: what is saved stays */
const start = async () => { vi.resetModules(); return import("./releases"); };

beforeEach(() => {
  site = {}; asked = []; saved = new Map();
  vi.stubGlobal("localStorage", { getItem: (k: string) => saved.get(k) ?? null, setItem: (k: string, v: string) => void saved.set(k, v) });
  vi.stubGlobal("fetch", async (url: string) => {
    const name = url.split("/releases/")[1], v = site[name];
    asked.push(name);
    if (v === undefined) throw new TypeError("no network");
    return v instanceof Uint8Array ? new Response(v.slice()) : Response.json(v);
  });
});
afterEach(() => vi.unstubAllGlobals());

describe("the list of the releases", () => {
  it("offers the newest one for this board, when it is newer than the drone's", async () => {
    const m = await start();
    site["manifest.json"] = { schema: 1, fc: { A: [rel("0.9.0"), rel("0.47.2"), rel("0.47.10")], N: [rel("1.0.0")] } };
    await m.releases.check();
    const r = m.releases.get();
    expect(m.releasesFor(drone([0, 46, 0]), r).map((x) => x.version)).toEqual(["0.47.10", "0.47.2", "0.9.0"]);
    expect(m.newRelease(drone([0, 46, 0]), r)?.version).toBe("0.47.10");
    for (const fw of [[0, 47, 10], [0, 48, 0], [1, 0, 0]]) expect(m.newRelease(drone(fw), r)).toBeNull();
    expect(m.newRelease(drone([0, 1, 0], "X"), r)).toBeNull();
    expect(m.newRelease(drone(null), r)).toBeNull();
  });
  it("stays without the network, and is asked once an hour", async () => {
    let m = await start();
    site["manifest.json"] = { schema: 1, fc: { A: [rel("0.47.0")] } };
    await m.releases.check();
    await m.releases.check();
    expect(asked).toHaveLength(1);
    m = await start();
    site = {};
    await m.releases.check(true);
    expect(m.releases.get().error).toBe("offline");
    expect(m.newRelease(drone([0, 46, 0]), m.releases.get())?.version).toBe("0.47.0");
  });
  it("by itself it fails in silence", async () => {
    const m = await start();
    await m.releases.check();
    expect(m.releases.get()).toMatchObject({ error: null, busy: null, at: 0 });
  });
  it("another format, or entries that are not right, are left out", async () => {
    const { parseManifest } = await start();
    expect(parseManifest({ schema: 2, fc: {} })).toBeNull();
    expect(parseManifest("<html>")).toBeNull();
    expect(parseManifest(null)).toBeNull();
    const bad = [rel("0.1"), rel("0.1.0", undefined, { file: "../../x.signed.bin" }), rel("0.2.0", undefined, { page: "javascript:alert(1)" }), rel("0.3.0", undefined, { sha256: 1 }), null];
    expect(parseManifest({ schema: 1, fc: { A: [...bad, rel("0.4.0")] } })!.A.map((x) => x.version)).toEqual(["0.4.0"]);
  });
  it("at every connection, and it remembers the board; the simulator has its own release", async () => {
    const m = await start();
    let now = drone(null), tell = () => {};
    const off = m.releases.watch({ subscribe: (f) => { tell = f; return () => {}; }, getSnapshot: () => now });
    await vi.waitFor(() => expect(m.releases.get().busy).toBeNull());
    await m.releases.check(true);
    expect(m.releases.get().error).toBe("offline");
    now = drone([0, 46, 0], "H", "sim"); tell();
    expect(m.releases.get().error).toBeNull();
    expect(m.releases.get().hw).toBeNull();
    expect(m.newRelease(now, m.releases.get())?.version).toBe("0.99.0");
    now = drone([0, 46, 0]); tell(); tell();
    expect(m.releases.get().hw).toBe("A");
    expect(asked).toHaveLength(3);
    off();
  });
});

describe("the file", () => {
  const image = demoImage([0, 47, 0], 50_000);
  it("is kept on the device and used without the network", async () => {
    let m = await start();
    const r = rel("0.47.0", image);
    site[r.file] = image;
    expect(await m.releases.download(r)).toEqual(image);
    expect(m.releases.get().kept).toBe(r.file);
    site = {};
    m = await start();
    const again = await m.releases.download(r);
    expect(asked).toHaveLength(1);
    expect(parseImage(again!).version).toBe("0.47.0");
  });
  it("damaged: not used and not kept", async () => {
    const m = await start();
    const r = rel("0.47.0", image);
    site[r.file] = image.map((x, i) => (i === 5000 ? x ^ 1 : x));
    expect(await m.releases.download(r)).toBeNull();
    expect(m.releases.get()).toMatchObject({ error: "damaged", kept: null, busy: null });
  });
  it("no room on the device: it is used all the same", async () => {
    const m = await start();
    vi.stubGlobal("localStorage", { getItem: () => null, setItem: () => { throw new Error("quota"); } });
    const r = rel("0.47.0", image);
    site[r.file] = image;
    expect(await m.releases.download(r)).toEqual(image);
    expect(m.releases.get().kept).toBeNull();
  });
});
