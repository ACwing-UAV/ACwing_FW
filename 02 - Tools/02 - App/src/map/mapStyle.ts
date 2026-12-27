/** How the ground map looks: few layers in quiet colours, so that the drone, home and the limit stand out. The two themes of the app.
 *  No sprites and no glyph files: names are drawn with the font of the app, and nothing but the tiles comes from the network. */
import type { LayerSpecification, StyleSpecification } from "maplibre-gl";

export type MapTheme = "dark" | "day";

const COLOURS = {
  dark: { ground: "#141827", green: "#17231f", water: "#1b2c4a", building: "#232a3d", road: "#39425c", path: "#2e364c", rail: "#4a4358", text: "#aab1c6", halo: "#0d0f17",
    track: "#9db8ff", limit: "#ff7a3d", area: "#7fe0a8" },
  day: { ground: "#eef1f3", green: "#dce9d8", water: "#b8d3ea", building: "#d9dde1", road: "#ffffff", path: "#c9ced4", rail: "#b9b3c4", text: "#3c4651", halo: "#ffffff",
    track: "#1f6fd6", limit: "#b23a09", area: "#13703f" },
} as const;

export const TILE_PROTOCOL = "acmap";

const empty = { type: "geojson", data: { type: "FeatureCollection", features: [] } } as const;

export function mapStyle(theme: MapTheme, maxZoom: number): StyleSpecification {
  const c = COLOURS[theme], G = "ground";
  const names = (id: string, layer: string, size: number, minzoom: number, line = false): LayerSpecification => ({
    id, type: "symbol", source: G, "source-layer": layer, minzoom,
    layout: { "text-field": ["get", "name"], "text-font": ["Archivo"], "text-size": size, "text-max-width": 8, ...(line ? { "symbol-placement": "line" as const } : {}) },
    paint: { "text-color": c.text, "text-halo-color": c.halo, "text-halo-width": 1.4 },
  });
  const road = (id: string, classes: string[], colour: string, w14: number, w18: number): LayerSpecification => ({
    id, type: "line", source: G, "source-layer": "transportation", filter: ["match", ["get", "class"], classes, true, false],
    layout: { "line-cap": "round", "line-join": "round" },
    paint: { "line-color": colour, "line-width": ["interpolate", ["exponential", 1.6], ["zoom"], 10, w14 / 4, 14, w14, 18, w18] },
  });
  return {
    version: 8,
    sources: {
      [G]: { type: "vector", tiles: [`${TILE_PROTOCOL}://{z}/{x}/{y}`], minzoom: 0, maxzoom: maxZoom },
      areas: empty, limit: empty, track: empty,
    },
    layers: [
      { id: "background", type: "background", paint: { "background-color": c.ground } },
      { id: "landcover", type: "fill", source: G, "source-layer": "landcover", filter: ["match", ["get", "class"], ["wood", "grass", "farmland"], true, false], paint: { "fill-color": c.green, "fill-opacity": 0.7 } },
      { id: "park", type: "fill", source: G, "source-layer": "park", paint: { "fill-color": c.green } },
      { id: "water", type: "fill", source: G, "source-layer": "water", paint: { "fill-color": c.water } },
      { id: "waterway", type: "line", source: G, "source-layer": "waterway", paint: { "line-color": c.water, "line-width": 2 } },
      { id: "building", type: "fill", source: G, "source-layer": "building", minzoom: 13, paint: { "fill-color": c.building } },
      road("path", ["path", "track"], c.path, 1, 6),
      road("street", ["service", "minor", "tertiary"], c.road, 2, 18),
      road("main", ["secondary", "primary", "trunk", "motorway"], c.road, 4, 28),
      road("rail", ["rail", "transit"], c.rail, 1.2, 4),
      names("street-name", "transportation_name", 11, 15, true),
      names("water-name", "water_name", 12, 10),
      names("place-name", "place", 14, 0),
      { id: "areas", type: "line", source: "areas", paint: { "line-color": c.area, "line-width": 1.5, "line-dasharray": [2, 2] } },
      { id: "limit", type: "line", source: "limit", paint: { "line-color": c.limit, "line-width": 2.5, "line-dasharray": [3, 2] } },
      { id: "track", type: "line", source: "track", layout: { "line-join": "round", "line-cap": "round" }, paint: { "line-color": c.track, "line-width": 3 } },
    ],
  };
}
