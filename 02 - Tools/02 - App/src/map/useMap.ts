/** React side of the map, shared by the cockpit and the map page. */
import { useEffect, useState, useSyncExternalStore } from "react";
import { drone, type DroneState } from "../link/drone";
import type { Bounds } from "./geo";
import type { Area } from "./tileStore";
import { mapTiles } from "./tiles";
import { flightTrack } from "./track";
import type { Overlay } from "./mapView";

/** the saved areas, newest first; null while they are being read */
export function useAreas(): Area[] | null {
  const v = useSyncExternalStore(mapTiles.store.subscribe, mapTiles.store.getVersion);
  const [list, setList] = useState<Area[] | null>(null);
  useEffect(() => {
    let on = true;
    mapTiles.store.areas().then((a) => on && setList(a), () => on && setList([]));
    return () => { on = false; };
  }, [v]);
  return list;
}

export function overlay(s: DroneState, areas: Bounds[] = []): Overlay {
  const T = flightTrack;
  T.update(s);          // the listeners of the drone have no order: the picture must have this position
  return {
    drone: T.position ?? T.last, heading: s.flight?.headingDeg ?? 0, stale: !T.fixed || s.link !== "connected",
    home: T.home, limit: drone.goesHome ? drone.param("gfMaxDist") : null, track: T.points, trackVersion: T.version, areas,
  };
}
