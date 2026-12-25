/** Sizes shared by the cockpit and the KILL buttons, which are two layers: the buttons must fall beside the sticks. */
import type { CSSProperties } from "react";

export interface View { w: number; h: number; phone: boolean; compactCockpit: boolean }

/** a phone held upright: no sticks, "turn the phone" */
export const upright = (v: View) => v.phone && v.h > v.w;

export const stickSize = (v: View) => (!v.compactCockpit ? 180 : v.w < 740 ? 128 : 140);

/** CSS variables of the layout: stick, stick to KILL, KILL to the centre */
export function geometry(v: View): CSSProperties {
  const small = v.compactCockpit && v.w < 740;
  return { "--stick": `${stickSize(v)}px`, "--ck-gap": small ? "20px" : "24px", "--ck-in": small ? "10px" : "12px" } as CSSProperties;
}
