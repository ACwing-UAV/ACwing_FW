import { SENSOR } from "../protocol/ids";
import { fwAtLeast } from "./fwVersion";

/** firmware 0.49 (control/fc_home.c): return to home and largest distance. Before it, a failsafe set to RTH lands on the spot
 *  and gfMaxDist has no effect: the app offers neither */
const SINCE = [0, 49, 0] as const;

/** no drone connected yet: yes, as the other settings that need the GPS */
export const goesHome = (caps: { sensors: number; fw: readonly number[] } | null | undefined) =>
  !caps || (!!(caps.sensors & SENSOR.GNSS) && fwAtLeast(caps.fw, SINCE));
