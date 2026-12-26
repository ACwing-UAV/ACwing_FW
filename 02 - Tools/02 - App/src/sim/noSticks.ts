/**
 * No RC with the link up (firmware 0.28.0, control/rc_gone.c): hover, after fsHoverTime LAND; the sticks back during
 * that hover give control back. A HOLD ordered by the pilot has no limit.
 */
import { AutoAction } from "../protocol/ids";

export const NO_STICKS_S = 0.25;          // after the RC went stale: 0.5 s from the last one

export class NoSticks {
  private s = 0;
  private holding = false;

  reset() {
    this.s = 0;
    this.holding = false;
  }

  /** the action to start now, or null. watched: in the air, app in control; link: the app is not silent */
  step(i: { watched: boolean; link: boolean; stale: boolean; auto: AutoAction; dt: number; hoverS: number }): AutoAction | null {
    if (!i.watched || !i.stale) {
      const mine = i.watched && this.holding && i.auto === AutoAction.HOLD;
      this.reset();
      return mine ? AutoAction.NONE : null;
    }
    if (!i.link) return null;
    if (this.holding && i.auto !== AutoAction.HOLD) this.reset();
    if (!this.holding && i.auto !== AutoAction.NONE) {
      this.s = 0;
      return null;
    }
    this.s += i.dt;
    if (this.s <= (this.holding ? i.hoverS : NO_STICKS_S)) return null;
    if (this.holding) {
      this.reset();
      return AutoAction.LAND;
    }
    this.holding = true;
    return AutoAction.HOLD;
  }
}
