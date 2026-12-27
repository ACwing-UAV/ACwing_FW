/** Map areas kept on this device for flights without a network. IndexedDB, or memory where it is missing (tests, some private
 *  windows). A database of its own: a full or broken one must not touch the flight logs. */
import type { Bounds } from "./geo";

export interface Area {
  id: string;
  bounds: Bounds;
  /** ISO date of the download */
  savedAt: string;
  tiles: number;
  bytes: number;
}

const DB = "acwing-maps", TILES = "tiles", AREAS = "areas";

export class TileStore {
  private db: Promise<IDBDatabase | null> | null = null;
  private memTiles = new Map<string, ArrayBuffer>();
  private memAreas = new Map<string, Area>();
  private listeners = new Set<() => void>();
  private version = 0;

  subscribe = (fn: () => void) => {
    this.listeners.add(fn);
    return () => void this.listeners.delete(fn);
  };
  getVersion = () => this.version;
  private changed() {
    this.version++;
    this.listeners.forEach((l) => l());
  }

  private open(): Promise<IDBDatabase | null> {
    return (this.db ??= new Promise((resolve) => {
      try {
        if (typeof indexedDB === "undefined") return resolve(null);
        const r = indexedDB.open(DB, 1);
        r.onupgradeneeded = () => {
          r.result.createObjectStore(TILES);
          r.result.createObjectStore(AREAS, { keyPath: "id" });
        };
        r.onsuccess = () => resolve(r.result);
        r.onerror = () => resolve(null);
      } catch {
        resolve(null);
      }
    }));
  }

  private run<T>(db: IDBDatabase, store: string, mode: IDBTransactionMode, fn: (s: IDBObjectStore) => IDBRequest<T> | void): Promise<T | undefined> {
    return new Promise((resolve, reject) => {
      const t = db.transaction(store, mode), q = fn(t.objectStore(store));
      t.oncomplete = () => resolve(q ? q.result : undefined);
      t.onerror = t.onabort = () => reject(t.error);
    });
  }

  async getTile(key: string): Promise<ArrayBuffer | undefined> {
    const db = await this.open();
    return db ? this.run<ArrayBuffer>(db, TILES, "readonly", (s) => s.get(key)) : this.memTiles.get(key);
  }

  async putTile(key: string, data: ArrayBuffer): Promise<void> {
    const db = await this.open();
    if (db) await this.run(db, TILES, "readwrite", (s) => s.put(data, key));
    else this.memTiles.set(key, data);
  }

  async deleteTiles(keys: string[]): Promise<void> {
    const db = await this.open();
    if (db) await this.run(db, TILES, "readwrite", (s) => keys.forEach((k) => s.delete(k)));
    else keys.forEach((k) => this.memTiles.delete(k));
  }

  async areas(): Promise<Area[]> {
    const db = await this.open();
    const all = db ? (await this.run<Area[]>(db, AREAS, "readonly", (s) => s.getAll())) ?? [] : [...this.memAreas.values()];
    return all.sort((a, b) => b.savedAt.localeCompare(a.savedAt));
  }

  async putArea(a: Area): Promise<void> {
    const db = await this.open();
    if (db) await this.run(db, AREAS, "readwrite", (s) => s.put(a));
    else this.memAreas.set(a.id, a);
    this.changed();
  }

  async deleteArea(id: string): Promise<void> {
    const db = await this.open();
    if (db) await this.run(db, AREAS, "readwrite", (s) => s.delete(id));
    else this.memAreas.delete(id);
    this.changed();
  }
}
