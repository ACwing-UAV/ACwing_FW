/**
 * Firmware 0.20.0 and later, indoors: after 1 s without the app the drone lands by itself, whatever fsAppShort and
 * fsAppLong say, and goes on landing when the link is back (control/land_lock.c, HANDOVER_INDOOR.md F1 and F8).
 */
const SINCE = [0, 20, 0];

/** fw = major, minor, patch of CAPS. Not known yet: false, so what an older firmware needs is still asked for. */
export function landsAloneIndoors(fw: readonly number[] | null | undefined): boolean {
  if (!fw) return false;
  const i = SINCE.findIndex((n, k) => (fw[k] ?? 0) !== n);
  return i < 0 || (fw[i] ?? 0) > SINCE[i];
}
