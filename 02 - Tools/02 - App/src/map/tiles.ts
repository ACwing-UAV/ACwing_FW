/** Tiles of the ground map: first from this device, then from the network. Without both the map stays empty, and the drone, home
 *  and the limit are drawn all the same. */
import { tileCount, tilesOf, type Bounds, type TileId } from "./geo";
import { openFreeMap, type MapProvider } from "./provider";
import { TileStore, type Area } from "./tileStore";

/** a saved area starts at this zoom level: farther views are of no use in flight */
export const AREA_ZOOM_MIN = 10;
/** largest area to save, in tiles of the last level: about 15 x 15 km in Italy, up to 30 MB in a city */
export const AREA_MAX_TILES = 64;
const PARALLEL = 4;
const TIMEOUT_MS = 15000;

/** Ends with one of `from`, or after TIMEOUT_MS. AbortSignal.any() and timeout() do the same, but not on iOS 15. */
async function limited<T>(from: (AbortSignal | undefined)[], job: (s: AbortSignal) => Promise<T>): Promise<T> {
  const c = new AbortController(), stop = () => c.abort();
  const timer = setTimeout(stop, TIMEOUT_MS);
  from.forEach((s) => (s?.aborted ? stop() : s?.addEventListener("abort", stop)));
  try {
    return await job(c.signal);
  } finally {
    clearTimeout(timer);
    from.forEach((s) => s?.removeEventListener("abort", stop));
  }
}

const keyOf = (t: TileId) => `${t.z}/${t.x}/${t.y}`;

export class Tiles {
  private tpl: Promise<string> | null = null;
  constructor(readonly provider: MapProvider = openFreeMap, readonly store = new TileStore()) {}

  private template(): Promise<string> {
    return (this.tpl ??= limited([], (s) => this.provider.template(s)).catch((e: unknown) => {
      this.tpl = null;       // no network now: ask again with the next tile
      throw e;
    }));
  }

  private async fetchTile(t: TileId, ...signals: (AbortSignal | undefined)[]): Promise<ArrayBuffer> {
    const url = (await this.template()).replace("{z}", `${t.z}`).replace("{x}", `${t.x}`).replace("{y}", `${t.y}`);
    return limited(signals, async (signal) => {
      const r = await fetch(url, { signal });
      if (!r.ok) throw new Error(`map tile: ${r.status}`);
      return r.arrayBuffer();
    });
  }

  async get(t: TileId, signal?: AbortSignal): Promise<ArrayBuffer> {
    const kept = await this.store.getTile(keyOf(t)).catch(() => undefined);
    return kept ?? this.fetchTile(t, signal);
  }

  /** may this view be saved? */
  fits(b: Bounds) {
    return tileCount(b, this.provider.maxZoom) <= AREA_MAX_TILES;
  }

  private list(b: Bounds) {
    return tilesOf(b, AREA_ZOOM_MIN, this.provider.maxZoom);
  }

  /** Downloads an area, or renews it (`id`). All or nothing: an area in the list has every tile. */
  async save(b: Bounds, onProgress: (done: number, total: number) => void, signal: AbortSignal, id = `${Date.now()}`): Promise<Area> {
    if (!this.fits(b)) throw new Error("area too large");
    const all = this.list(b), todo = [...all];
    let done = 0, bytes = 0;
    const stop = new AbortController();
    const check = () => { if (signal.aborted || stop.signal.aborted) throw new Error("stopped"); };
    onProgress(0, all.length);
    const worker = async () => {
      for (let t = todo.shift(); t; t = todo.shift()) {
        check();
        const data = await this.fetchTile(t, signal, stop.signal);
        check();
        await this.store.putTile(keyOf(t), data);
        bytes += data.byteLength;
        onProgress(++done, all.length);
      }
    };
    const jobs = Array.from({ length: PARALLEL }, worker);
    try {
      await Promise.all(jobs);
    } catch (e) {
      stop.abort();
      await Promise.allSettled(jobs);        // nobody writes any more: now the leftovers can go
      await this.drop(all).catch(() => undefined);
      throw e;
    }
    const area: Area = { id, bounds: b, savedAt: new Date().toISOString(), tiles: all.length, bytes };
    await this.store.putArea(area);
    return area;
  }

  async remove(a: Area): Promise<void> {
    await this.store.deleteArea(a.id);
    await this.drop(this.list(a.bounds));
  }

  /** deletes the tiles that no saved area uses */
  private async drop(tiles: TileId[]) {
    const used = new Set((await this.store.areas()).flatMap((a) => this.list(a.bounds).map(keyOf)));
    await this.store.deleteTiles(tiles.map(keyOf).filter((k) => !used.has(k)));
  }
}

export const mapTiles = new Tiles();
