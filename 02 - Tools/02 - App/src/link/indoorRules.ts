import { SENSOR } from "../protocol/ids";

/** parameter flightArea */
export const FlightArea = { AUTO: 0, INDOOR: 1, OUTDOOR: 2 } as const;

/**
 * Indoor rules of the firmware (control/indoor_rules.c): no ACRO, hand launch or flip, and arming needs the ToF.
 * "Auto" = a drone without a GNSS board. The drone decides; the app only hides what it would refuse.
 */
export function indoorRules(area: number, sensors: number): boolean {
  if (area === FlightArea.OUTDOOR) return false;
  if (area === FlightArea.INDOOR) return true;
  return !(sensors & SENSOR.GNSS);
}

/** Most that the sticks may ask for indoors, whatever the parameters say (indr_limit(), firmware >= 0.19, and
 *  FC_INDOOR_HSPEED, which follows flightArea since 0.20.0): deg, deg/s, m/s */
export const ROOM_LIMIT = { maxTilt: 30, maxYawRate: 120, maxHSpeed: 2 } as const;

/** Height limit for the cockpit, m: gfCeiling counts only indoors (ceiling_h_kind(), firmware >= 0.20) */
export const ceilingShown = (indoor: boolean, gfCeiling: number, gfMaxAlt: number) =>
  indoor ? Math.min(gfCeiling, gfMaxAlt) : gfMaxAlt;
