/** Geometry of the map. Pure module: no DOM, no map library. Distances of a flight (under 1 km): a flat earth is enough. */
export interface LatLon { lat: number; lon: number }
/** west, south, east, north, degrees */
export interface Bounds { w: number; s: number; e: number; n: number }
export interface TileId { z: number; x: number; y: number }

const D2R = Math.PI / 180;
/** metres in one degree of latitude; the same number as the simulator */
const M_PER_DEG = 111320;
/** the map projection ends here */
const LAT_MAX = 85.0511;

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

/** the point `dist` metres away in the direction `bearing` (degrees, clockwise from north) */
export const project = (p: LatLon, bearing: number, dist: number): LatLon => ({
  lat: p.lat + (dist * Math.cos(bearing * D2R)) / M_PER_DEG,
  lon: p.lon + (dist * Math.sin(bearing * D2R)) / (M_PER_DEG * Math.cos(p.lat * D2R)),
});

/** metres */
export const distance = (a: LatLon, b: LatLon) =>
  Math.hypot((b.lat - a.lat) * M_PER_DEG, (b.lon - a.lon) * M_PER_DEG * Math.cos(((a.lat + b.lat) / 2) * D2R));

/** closed ring around `c`, [lon, lat] as GeoJSON wants */
export function ring(c: LatLon, radius: number, points = 72): [number, number][] {
  return Array.from({ length: points + 1 }, (_, i) => {
    const p = project(c, ((i % points) * 360) / points, radius);
    return [p.lon, p.lat];
  });
}

/** metres in one pixel of a 512 px tile world */
const metresPerPx = (lat: number, zoom: number) => (40075016.7 * Math.cos(lat * D2R)) / (512 * 2 ** zoom);

export const ZOOM_NEAR = 18;
export const ZOOM_FAR = 13;

/** Zoom that keeps a point `dist` metres from the centre inside `px` pixels, in steps of half a level. `now` is kept until the
 *  point is about to leave, or half the size would do: the map must not breathe with each metre. */
export function zoomFor(dist: number, px: number, lat: number, now: number | null = null): number {
  const fits = (z: number, m: number) => m <= px * metresPerPx(lat, z);
  if (now !== null && fits(now, dist) && !fits(now + 1, dist * 1.3)) return now;
  for (let z = ZOOM_NEAR; z > ZOOM_FAR; z -= 0.5) if (fits(z, dist * 1.15)) {
    return z;
  }
  return ZOOM_FAR;
}

const tileX = (lon: number, z: number) => Math.floor(((lon + 180) / 360) * 2 ** z);
const tileY = (lat: number, z: number) => {
  const r = clamp(lat, -LAT_MAX, LAT_MAX) * D2R;
  return Math.floor(((1 - Math.asinh(Math.tan(r)) / Math.PI) / 2) * 2 ** z);
};

/** how many tiles of one zoom level touch the area; cheap, also for the whole world */
export function tileCount(b: Bounds, z: number): number {
  const max = 2 ** z - 1, c = (v: number) => clamp(v, 0, max);
  return (c(tileX(b.e, z)) - c(tileX(b.w, z)) + 1) * (c(tileY(b.s, z)) - c(tileY(b.n, z)) + 1);
}

/** the tiles that touch the area, from zMin to zMax */
export function tilesOf(b: Bounds, zMin: number, zMax: number): TileId[] {
  const out: TileId[] = [];
  for (let z = zMin; z <= zMax; z++) {
    const max = 2 ** z - 1, c = (v: number) => clamp(v, 0, max);
    for (let x = c(tileX(b.w, z)); x <= c(tileX(b.e, z)); x++)
      for (let y = c(tileY(b.n, z)); y <= c(tileY(b.s, z)); y++) out.push({ z, x, y });
  }
  return out;
}

/** the area with `m` metres more on each side */
export function grown(b: Bounds, m: number): Bounds {
  const a = project({ lat: b.s, lon: b.w }, 180, m), c = project({ lat: b.n, lon: b.e }, 0, m);
  return { s: a.lat, n: c.lat, w: project({ lat: b.s, lon: b.w }, 270, m).lon, e: project({ lat: b.n, lon: b.e }, 90, m).lon };
}
export const centre = (b: Bounds): LatLon => ({ lat: (b.s + b.n) / 2, lon: (b.w + b.e) / 2 });
