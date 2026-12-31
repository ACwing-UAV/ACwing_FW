/** Frame profiles, as control/frame.c of the firmware (parameter `frame`). */
export const Frame = { NONE: 0, B1: 1, BENCH: 2, CUSTOM: 3 } as const;

/** the values the drone writes in its parameters when a profile is chosen */
export const FRAME_VALUES: Record<number, Record<string, number>> = {
  [Frame.B1]: { hoverThr: 0.17, thrCurve: 0.35, motorMax: 0.8, battCells: 4, fsAppLong: 1, fsRadio: 1 },
  [Frame.BENCH]: { hoverThr: 0.51, thrCurve: 1, motorMax: 1, battCells: 1 },
};

/** a cell above this voltage: the number of cells is wrong */
const CELL_V_MAX = 4.5;

export const frameReady = (frame: number, cells: number, vCell = 0) => frame > 0 && cells > 0 && vCell < CELL_V_MAX;

/** highest thrust of a motor now (mixer_ceiling() of the firmware) */
export function thrustTop(motorMax: number, curve: number, vCell: number) {
  const u = motorMax / Math.max(1, 4.2 / vCell);
  return curve * u * u + (1 - curve) * u;
}
