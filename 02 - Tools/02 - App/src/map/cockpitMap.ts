/** The map of the cockpit: one for the whole session, made on the ground.
 *
 *  RC goes out only while the page draws (link/rcGate.ts, 200 ms). Loading the library and building the first picture can stop a phone
 *  for longer, so both happen before the motors are armed. In flight the map is only shown and hidden. The cockpit can close and open
 *  again (settings): the element with the map waits here and is put back. */
import type { LatLon } from "./geo";
import type { MapTheme } from "./mapStyle";
import type { MapView } from "./mapView";

type State = "none" | "loading" | "ready" | "failed";

class CockpitMap {
  state: State = "none";
  view: MapView | null = null;
  readonly host = typeof document === "undefined" ? null : document.createElement("div");
  private listeners = new Set<() => void>();

  subscribe = (fn: () => void) => {
    this.listeners.add(fn);
    return () => void this.listeners.delete(fn);
  };
  getState = () => this.state;
  private set(s: State) {
    this.state = s;
    this.listeners.forEach((l) => l());
  }

  /** onGround: asked again after the download of the library, which can take longer than the pilot to arm */
  async prepare(centre: LatLon, look: { theme: MapTheme; imperial: boolean }, onGround: () => boolean) {
    if ((this.state !== "none" && this.state !== "failed") || !this.host || !onGround()) return;
    this.set("loading");
    try {
      const { MapView } = await import("./mapView");
      if (!onGround()) return this.set("none");
      this.host.className = "ck-map-host";
      this.view = new MapView(this.host, { interactive: false, centre, zoom: 17, ...look });
      this.set("ready");
    } catch {
      this.set("failed");        // no WebGL, or the library is not on this device
    }
  }
}

export const cockpitMap = new CockpitMap();
