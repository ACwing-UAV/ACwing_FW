/** How the motor stop is asked for (HANDOVER_INDOOR.md, A6; owner, 2026-12-25). */
import { Model } from "../protocol/ids";
import type { CapsMsg } from "../protocol/messages";

/** The one place where the app tells an indoor drone for the KILL. Before the CAPS frame: the longer, outdoor rule. */
export const indoorDrone = (caps: Pick<CapsMsg, "model"> | null): boolean => !!caps && caps.model !== Model.OUTDOOR;

/** Indoor: 0.5 s, nothing to confirm. Outdoor: 2 s, and in the air a confirmation if the setting asks for it. */
export function killRule(indoor: boolean, inAir: boolean, killConfirm: boolean): { holdMs: number; confirm: boolean } {
  return indoor ? { holdMs: 500, confirm: false } : { holdMs: 2000, confirm: inAir && killConfirm };
}
