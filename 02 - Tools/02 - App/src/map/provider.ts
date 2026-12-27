/** Where the ground map comes from (ADR 0014, ADR 0028). Another source is another object of this type; its tiles must follow the
 *  OpenMapTiles schema, which is the one that mapStyle.ts draws. */
export interface MapProvider {
  name: string;
  /** last zoom level with tiles of its own; closer views enlarge it */
  maxZoom: number;
  /** the licences ask for these names on the map */
  credits: { text: string; url: string }[];
  /** "https://.../{z}/{x}/{y}.pbf": asked to the server, because it changes with each edition of the map */
  template(signal?: AbortSignal): Promise<string>;
}

/** openfreemap.org: OpenStreetMap data, no key, no account, no limit on the requests */
export const openFreeMap: MapProvider = {
  name: "OpenFreeMap",
  maxZoom: 14,
  credits: [
    { text: "OpenFreeMap", url: "https://openfreemap.org" },
    { text: "© OpenMapTiles", url: "https://www.openmaptiles.org/" },
    { text: "© OpenStreetMap", url: "https://www.openstreetmap.org/copyright" },
  ],
  async template(signal) {
    const r = await fetch("https://tiles.openfreemap.org/planet", { signal });
    if (!r.ok) throw new Error(`map server: ${r.status}`);
    const t = ((await r.json()) as { tiles?: unknown }).tiles;
    if (!Array.isArray(t) || typeof t[0] !== "string" || !t[0].startsWith("https://")) throw new Error("map server: no tiles");
    return t[0];
  },
};
