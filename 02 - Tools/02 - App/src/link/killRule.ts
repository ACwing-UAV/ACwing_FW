/** How the motor stop is asked for (HANDOVER_INDOOR.md, A6; owner, 2026-12-25). */

/** Indoor: 0.5 s, nothing to confirm. Outdoor: 2 s, and in the air a confirmation if the setting asks for it. */
export function killRule(indoor: boolean, inAir: boolean, killConfirm: boolean, stand = false): { holdMs: number; confirm: boolean } {
  if (stand) return { holdMs: 500, confirm: false };          // tuning stand: the drone cannot fall
  return indoor ? { holdMs: 500, confirm: false } : { holdMs: 2000, confirm: inAir && killConfirm };
}
