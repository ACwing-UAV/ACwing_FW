import { fwAtLeast } from "./fwVersion";

/**
 * Firmware 0.20.0 and later, indoors: after 1 s without the app the drone lands by itself, whatever fsAppShort and
 * fsAppLong say, and goes on landing when the link is back (control/land_lock.c, HANDOVER_INDOOR.md F1 and F8).
 */
const SINCE = [0, 20, 0];

/** Not known yet: false, so what an older firmware needs is still asked for. */
export const landsAloneIndoors = (fw: readonly number[] | null | undefined) => fwAtLeast(fw, SINCE);
