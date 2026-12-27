/** Where the drone is, where it was and where home is, for the map. Fed by the telemetry, also with the map closed.
 *
 *  The protocol has no message with the position of home: FLIGHT gives distance (whole metres) and direction from the drone, NAV the
 *  position. The two frames are not of the same instant, so in motion the result moves by some metres. Home is therefore held, and
 *  replaced by a sample taken at a lower speed, or when the drone really has another home. */
import type { DroneState } from "../link/drone";
import { ArmState, FF } from "../protocol/ids";
import { distance, project, type LatLon } from "./geo";

export interface LastSeen extends LatLon { at: number; name: string }

/** a new point of the track every so many metres */
const STEP_M = 2;
/** beyond this every second point goes: 1000 points draw fast on any phone */
const TRACK_MAX = 1000;
/** home elsewhere for so many samples (5 Hz): the drone has set another one */
const HOME_MOVED_M = 15;
const HOME_MOVED_N = 5;
const SAVE_MS = 5000;
const KEY = "acwing.map.last.v1";

export type Source = Pick<DroneState, "nav" | "flight" | "caps" | "deviceName" | "transport">;

export class FlightTrack {
  /** the last one known */
  position: LatLon | null = null;
  /** the receiver has a solution now */
  fixed = false;
  home: LatLon | null = null;
  points: LatLon[] = [];
  /** changes with `points` */
  version = 0;
  last: LastSeen | null = load();

  private nav: DroneState["nav"] = null;
  private armed = false;
  private homeSpeed = Infinity;
  private moved = 0;
  private savedAt = 0;

  update(s: Source, now = Date.now()) {
    const armed = s.flight?.arm === ArmState.ARMED;
    if (armed && !this.armed) this.restart();
    this.armed = armed;
    if (s.nav === this.nav) return;          // no new position
    this.nav = s.nav;
    const n = s.nav;
    // 0/0 is what a receiver without a solution sends
    this.fixed = !!n && n.fix === 3 && (n.lat !== 0 || n.lon !== 0);
    if (!n || !this.fixed) return;
    this.position = { lat: n.lat, lon: n.lon };
    this.updateHome(s.flight, this.position);
    this.append(this.position);
    if (s.transport !== "sim") this.remember({ ...this.position, at: now, name: s.caps?.name || s.deviceName || "ACwing" }, now);
  }

  private restart() {
    this.points = [];
    this.version++;
    this.home = null;
    this.homeSpeed = Infinity;
    this.moved = 0;
  }

  private updateHome(f: DroneState["flight"], p: LatLon) {
    if (!f || !(f.flags & FF.HOME_SET) || f.homeDistM === null) return;
    const home = project(p, f.homeBearingDeg, f.homeDistM), v = f.groundSpeedMs;
    this.moved = this.home && distance(home, this.home) > HOME_MOVED_M + v ? this.moved + 1 : 0;
    if (!this.home || v < this.homeSpeed || this.moved >= HOME_MOVED_N) {
      this.home = home;
      this.homeSpeed = v;
      this.moved = 0;
    }
  }

  private append(p: LatLon) {
    const end = this.points[this.points.length - 1];
    if (!this.armed || (end && distance(end, p) < STEP_M)) return;
    this.points.push(p);
    if (this.points.length > TRACK_MAX) this.points = this.points.filter((_, i) => i % 2 === 0 || i === this.points.length - 1);
    this.version++;
  }

  private remember(l: LastSeen, now: number) {
    this.last = l;
    if (now - this.savedAt < SAVE_MS) return;
    this.savedAt = now;
    try {
      localStorage.setItem(KEY, JSON.stringify(l));
    } catch {
      /* not kept: still known until the app closes */
    }
  }
}

function load(): LastSeen | null {
  try {
    const v = JSON.parse(localStorage.getItem(KEY) ?? "null") as LastSeen | null;
    return v && Number.isFinite(v.lat) && Number.isFinite(v.lon) && Number.isFinite(v.at) ? { ...v, name: String(v.name) } : null;
  } catch {
    return null;
  }
}

export const flightTrack = new FlightTrack();
