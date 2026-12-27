/** The ground map behind the cockpit, instead of the horizon. North up, the drone in the centre, home always in view. No gestures: the
 *  fingers are on the sticks. */
import { useEffect, useRef, useSyncExternalStore, type RefObject } from "react";
import { drone } from "../link/drone";
import { ArmState } from "../protocol/ids";
import { useDrone, useRoute, useSettings, useViewport } from "../ui/hooks";
import { cockpitMap } from "./cockpitMap";
import type { Pad } from "./mapView";
import { distance, zoomFor } from "./geo";
import { mapTiles } from "./tiles";
import { overlay } from "./useMap";
import { flightTrack } from "./track";

export const useCockpitMap = () => useSyncExternalStore(cockpitMap.subscribe, cockpitMap.getState);

const onGround = () => drone.getSnapshot().flight?.arm !== ArmState.ARMED;

/** where the map waits while the cockpit is closed: full size but not visible, so it loads the ground around the drone */
let parking: HTMLElement | null = null;

/** what the bars, the tapes, the buttons and the sticks of the cockpit cover */
const PAD: Record<"compact" | "wide", Pad> = {
  compact: { top: 104, bottom: 128, left: 190, right: 190 },
  wide: { top: 130, bottom: 160, left: 270, right: 290 },
};

/** Follows the drone. idle: no work at all */
function useFollow(box: RefObject<HTMLElement | null>, idle: boolean) {
  const vp = useViewport(), pad = PAD[vp.compactCockpit ? "compact" : "wide"];
  const s = useDrone(), state = useCockpitMap(), zoom = useRef<number | null>(null);
  useEffect(() => {
    const v = cockpitMap.view, b = box.current;
    if (!v || !b || idle) return;
    const o = overlay(s);
    v.update(o);
    if (!o.drone) return;
    const room = Math.max(120, Math.min(b.clientWidth - pad.left - pad.right, b.clientHeight - pad.top - pad.bottom));
    const d = o.home ? distance(o.drone, o.home) : 0;
    zoom.current = zoomFor(d, room * 0.45, o.drone.lat, zoom.current);
    v.look(o.drone, zoom.current, pad);
  }, [s.nav, s.flight, s.link, state, idle, vp.w, vp.h]);   // eslint-disable-line react-hooks/exhaustive-deps
}

/** In the app, on every page: outdoors the drone is armed from the connect page, before the cockpit opens. */
export function MapKeeper() {
  const s = useDrone(), st = useSettings(), state = useCockpitMap();
  const box = useRef<HTMLDivElement>(null);
  const [page] = useRoute();
  const armed = !onGround(), want = st.map && drone.hasGps, known = flightTrack.fixed;
  const theme = st.theme, imperial = st.units === "imperial";

  // the track and home are followed also where no map is shown
  useEffect(() => {
    const off = drone.subscribe(() => flightTrack.update(drone.getSnapshot()));
    return () => { off(); };
  }, []);
  useEffect(() => {
    const host = cockpitMap.host;
    parking = box.current;
    if (host && parking && !host.parentElement) parking.appendChild(host);
    return () => { parking = null; };
  }, []);
  useEffect(() => {
    if (want && known && !armed && flightTrack.position) void cockpitMap.prepare(flightTrack.position, { theme, imperial }, onGround);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [want, known, armed]);
  useEffect(() => cockpitMap.view?.setLook(theme, imperial), [state, theme, imperial]);
  useFollow(box, !want || armed || page === "cockpit" || !s.nav);
  return <div ref={box} className="ck-map park off" aria-hidden="true" />;
}

export function CockpitMapLayer({ visible }: { visible: boolean }) {
  const state = useCockpitMap(), box = useRef<HTMLDivElement>(null);
  // the element with the map moves here, and back when the cockpit closes
  useEffect(() => {
    const host = cockpitMap.host;
    if (!host || !box.current) return;
    box.current.appendChild(host);
    cockpitMap.view?.resize();
    return () => { if (parking) parking.appendChild(host); else host.remove(); };
  }, [state]);
  useFollow(box, !visible && !onGround());

  return (
    <div ref={box} className={`ck-map${visible ? "" : " off"}`} aria-hidden="true">
      {/* the licences ask for the names; no links here, one would leave the cockpit in flight */}
      <span className="map-credits">{mapTiles.provider.credits.map((c) => c.text).join(" · ")}</span>
    </div>
  );
}
