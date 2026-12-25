/**
 * EVENT 48 FLIGHT_RECORD (firmware >= 0.24, control/flight_rec.h): the link during the flight that just ended and why
 * its last landing began. Sent at every disarm, just before DISARMED.
 */
export type FlightRecord = { longestMs: number; gaps: number; reason: number; bridgeResets: number };

/** a silence above this counts as a gap (FR_GAP_MS, acceptance test 1) */
export const GAP_MS = 250;

export const unpackFlightRecord = (arg: number): FlightRecord =>
  ({ longestMs: arg & 0xffff, gaps: (arg >>> 16) & 0xff, reason: (arg >>> 24) & 0x0f, bridgeResets: (arg >>> 28) & 0x07 });

export const packFlightRecord = (r: FlightRecord) =>
  (Math.min(65535, Math.round(r.longestMs)) | (Math.min(255, r.gaps) << 16) | ((r.reason & 0x0f) << 24) | (Math.min(7, r.bridgeResets) << 28)) | 0;
