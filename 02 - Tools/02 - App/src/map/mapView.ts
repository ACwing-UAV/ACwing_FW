/** The map library behind a small interface. The only file that loads MapLibre (1 MB): import it with import(), never directly. */
import { addProtocol, Map as Gl, Marker, ScaleControl, setWorkerUrl, type GeoJSONSource } from "maplibre-gl";
import "maplibre-gl/dist/maplibre-gl.css";
import workerUrl from "maplibre-gl/dist/maplibre-gl-worker.mjs?worker&url";
import { ring, type Bounds, type LatLon } from "./geo";
import { mapStyle, TILE_PROTOCOL, type MapTheme } from "./mapStyle";
import { mapTiles } from "./tiles";

setWorkerUrl(new URL(workerUrl, location.href).href);
addProtocol(TILE_PROTOCOL, async (req, abort) => {
  const [z, x, y] = req.url.slice(`${TILE_PROTOCOL}://`.length).split("/").map(Number);
  return { data: await mapTiles.get({ z, x, y }, abort.signal) };
});

/** pixels */
export interface Pad { top: number; bottom: number; left: number; right: number }

export interface Overlay {
  drone: LatLon | null;
  heading: number;
  /** the position is old: link lost, or no GNSS solution now */
  stale: boolean;
  home: LatLon | null;
  /** metres from home; null: the drone keeps none */
  limit: number | null;
  track: LatLon[];
  trackVersion: number;
  areas: Bounds[];
}

const symbol = (cls: string, path: string) => {
  const e = document.createElement("div");
  e.className = `map-mark ${cls}`;
  e.innerHTML = `<svg width="36" height="36" viewBox="0 0 36 36" aria-hidden="true"><path d="${path}"/></svg>`;
  return e;
};

const line = (rings: [number, number][][]) => ({
  type: "FeatureCollection" as const,
  features: rings.map((coordinates) => ({ type: "Feature" as const, properties: {}, geometry: { type: "LineString" as const, coordinates } })),
});

export class MapView {
  private gl: Gl;
  private scale: ScaleControl;
  private drone = new Marker({ element: symbol("drone", "M18 3 L29 31 L18 25 L7 31 Z"), rotationAlignment: "map" });
  private home = new Marker({ element: symbol("home", "M6 18 L18 7 L30 18 M10 15 V29 H26 V15") });
  private shown = { drone: false, home: false };
  private drawn = { limit: "", track: -1, areas: "" };
  private last: Overlay | null = null;
  private theme: MapTheme;

  /** throws without WebGL */
  constructor(readonly host: HTMLElement, o: { interactive: boolean; theme: MapTheme; imperial: boolean; centre: LatLon; zoom: number; moved?: () => void }) {
    this.theme = o.theme;
    this.gl = new Gl({
      container: host, style: mapStyle(o.theme, mapTiles.provider.maxZoom), center: [o.centre.lon, o.centre.lat], zoom: o.zoom,
      interactive: o.interactive, dragRotate: false, pitchWithRotate: false, touchPitch: false, maxPitch: 0,
      attributionControl: false, fadeDuration: 0, maxZoom: 19,
      pixelRatio: Math.min(devicePixelRatio || 1, 2),      // 3 on some phones: twice the work, no gain
    });
    this.gl.touchZoomRotate.disableRotation();
    this.gl.keyboard.disableRotation();
    this.scale = new ScaleControl({ maxWidth: 90, unit: o.imperial ? "imperial" : "metric" });
    this.gl.addControl(this.scale, "bottom-left");
    this.gl.on("error", () => undefined);          // a tile that is not here: the map stays empty there, no message for each
    this.gl.on("style.load", () => {
      this.drawn = { limit: "", track: -1, areas: "" };
      if (this.last) this.update(this.last);
    });
    if (o.moved) this.gl.on("moveend", o.moved);
  }

  setLook(theme: MapTheme, imperial: boolean) {
    this.scale.setUnit(imperial ? "imperial" : "metric");
    if (theme === this.theme) return;
    this.theme = theme;
    this.gl.setStyle(mapStyle(theme, mapTiles.provider.maxZoom), { diff: false });
  }

  update(o: Overlay) {
    this.last = o;
    this.place("drone", o.drone);
    this.drone.setRotation(o.heading);
    this.drone.getElement().classList.toggle("old", o.stale);
    this.place("home", o.home);
    const limit = o.home && o.limit ? `${o.home.lat},${o.home.lon},${o.limit}` : "none";
    if (limit !== this.drawn.limit && this.draw("limit", o.home && o.limit ? [ring(o.home, o.limit)] : [])) this.drawn.limit = limit;
    if (o.trackVersion !== this.drawn.track && this.draw("track", o.track.length > 1 ? [o.track.map((p) => [p.lon, p.lat])] : [])) this.drawn.track = o.trackVersion;
    const areas = JSON.stringify(o.areas);
    if (areas !== this.drawn.areas && this.draw("areas", o.areas.map((b) => [[b.w, b.s], [b.e, b.s], [b.e, b.n], [b.w, b.n], [b.w, b.s]]))) this.drawn.areas = areas;
  }

  private draw(id: string, rings: [number, number][][]): boolean {
    const s = this.gl.getSource<GeoJSONSource>(id);
    void s?.setData(line(rings));
    return !!s;          // the style is still loading: again at "style.load"
  }

  private place(which: "drone" | "home", p: LatLon | null) {
    if (p) this[which].setLngLat([p.lon, p.lat]);
    if (!!p === this.shown[which]) return;
    this.shown[which] = !!p;
    if (p) this[which].addTo(this.gl);
    else this[which].remove();
  }

  /** at once, without an animation; pad: what the cockpit covers, the point goes to the middle of the rest */
  look(c: LatLon, zoom: number, pad: Pad = { top: 0, bottom: 0, left: 0, right: 0 }) {
    this.gl.jumpTo({ center: [c.lon, c.lat], zoom, padding: pad });
  }

  show(b: Bounds) {
    this.gl.fitBounds([[b.w, b.s], [b.e, b.n]], { animate: false, padding: 20 });
  }

  centre(): LatLon {
    const c = this.gl.getCenter().wrap();
    return { lat: c.lat, lon: c.lng };
  }

  zoom() {
    return this.gl.getZoom();
  }

  bounds(): Bounds {
    const b = this.gl.getBounds();
    return { w: b.getWest(), s: b.getSouth(), e: b.getEast(), n: b.getNorth() };
  }

  resize() {
    this.gl.resize();
  }

  destroy() {
    this.gl.remove();
  }
}
