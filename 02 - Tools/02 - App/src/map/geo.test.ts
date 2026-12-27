import { describe, expect, it } from "vitest";
import { distance, grown, project, ring, tileCount, tilesOf, ZOOM_FAR, ZOOM_NEAR, zoomFor } from "./geo";

const P = { lat: 45, lon: 9 };

describe("geometry of the map", () => {
  it.each([0, 90, 180, 270, 37])("a point projected 200 m at %i° is 200 m away", (b) => {
    const q = project(P, b, 200);
    expect(distance(P, q)).toBeCloseTo(200, 1);
    if (b === 0) expect(q.lat).toBeGreaterThan(P.lat);
    if (b === 90) expect(q.lon).toBeGreaterThan(P.lon);
  });
  it("the ring is closed, every point at the radius", () => {
    const r = ring(P, 150);
    expect(r[0]).toEqual(r[r.length - 1]);
    for (const [lon, lat] of r) expect(distance(P, { lat, lon })).toBeCloseTo(150, 0);
  });
  // tile numbers seen on the server of OpenFreeMap for this place
  it("finds the tile of a place", () => {
    const b = { w: 14.248, e: 14.248, s: 40.837, n: 40.837 };
    expect(tilesOf(b, 13, 14)).toEqual([{ z: 13, x: 4420, y: 3076 }, { z: 14, x: 8840, y: 6152 }]);
  });
  it("counts what it lists, and the whole world without listing it", () => {
    const b = { w: 9, e: 9.1, s: 45, n: 45.1 };
    expect(tilesOf(b, 14, 14)).toHaveLength(tileCount(b, 14));
    expect(tileCount({ w: -300, e: 300, s: -90, n: 90 }, 14)).toBe(4 ** 14);
  });
  it("grows an area by the same metres on each side", () => {
    const g = grown({ w: 9, e: 9, s: 45, n: 45 }, 500);
    for (const q of [{ lat: g.n, lon: 9 }, { lat: g.s, lon: 9 }, { lat: 45, lon: g.w }, { lat: 45, lon: g.e }]) expect(distance(P, q)).toBeCloseTo(500, 0);
  });
  it("home stays in view up to the largest distance, and the zoom does not change with each metre", () => {
    let z: number | null = null, changes = 0;
    for (let d = 0; d <= 500; d++) {
      const n = zoomFor(d, 120, P.lat, z);
      if (n !== z) changes++;
      z = n;
      const m = (40075016.7 * Math.cos((P.lat * Math.PI) / 180)) / (512 * 2 ** n);
      expect(d).toBeLessThanOrEqual(120 * m);
    }
    expect(changes).toBeLessThan(12);
    expect(z).toBeGreaterThanOrEqual(ZOOM_FAR);
    // back at home: near again, and no swing around one distance
    expect(zoomFor(0, 120, P.lat, z)).toBe(ZOOM_NEAR);
    const a = zoomFor(200, 120, P.lat, null);
    for (const d of [198, 202, 199, 201]) expect(zoomFor(d, 120, P.lat, a)).toBe(a);
  });
});
