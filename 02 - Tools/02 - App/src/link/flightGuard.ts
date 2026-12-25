/**
 * What the app does with the drone when the pilot can no longer see or touch it (HANDOVER_INDOOR.md, A2).
 *
 *   indoors    in the air                                            armed on the ground
 *  inactive    sticks to neutral, HOLD                               DISARM
 *  leaving     LAND, sticks to neutral, LAND twice more              DISARM three times
 *  background  LAND, sticks to neutral, LAND twice more,             DISARM three times
 *              then no RC and no HEARTBEAT: silence is the back-up
 *
 * "leaving" exists only in the native apps, and is what usually comes before the background: LAND goes out while the page
 * still runs. The background repeats it as a new order, in case the first one was lost.
 *
 * LAND goes first: a phone may stop the page right after the event, and a LAND without fresh RC has neutral sticks after
 * 0.25 s anyway. Its three copies have the same seq: the drone executes one. Coming back gives no control: the pilot
 * takes it (controlLease.ts).
 *
 * Outdoors, in the air, in every case: sticks to neutral and HOLD at once (decision of the owner, 2026-12-25). In the
 * background silence follows, and with it the failsafe set in the drone. The sticks give control back, without a button.
 * Each HOLD is a new order: one that overtakes the neutral RC in the write queue is cancelled by the drone, because the
 * sticks it knows are still moved. On the ground nothing: the drone disarms by itself when the app is silent.
 *
 * It does nothing with the ELRS radio in control (the firmware would execute a LAND or HOLD of the app even then), and
 * nothing while a KILL is under way. HOLD is sent only if the drone reports no automatic action: it would end a landing.
 */
import { ArmState, AutoAction, FF, InputSource, OP } from "../protocol/ids";
import type { FlightMsg } from "../protocol/messages";
import type { AppLife, AppState } from "./appLife";

export const REPEATS = 3;
export const REPEAT_MS = 40;

/** the part of Drone that is needed here */
export interface GuardedDrone {
  view(): { flight: FlightMsg | null; indoor: boolean; killing: boolean };
  /** no more RC from the pilot, one neutral RC frame */
  takeAway(): void;
  /** how long the app was covered, for the cockpit */
  awayFor(ms: number): void;
  holdOnce(): void;
  /** takes back the orders that `op` makes pointless; returns the function that writes it, always with the same seq */
  order(op: typeof OP.LAND | typeof OP.DISARM): () => void;
  /** no RC and no HEARTBEAT */
  mute(on: boolean): void;
}

/** how far the app is from the pilot: a step back that is not "active" is only the way home */
const DEPTH: Record<AppState, number> = { active: 0, inactive: 1, leaving: 2, background: 3 };

export class FlightGuard {
  private state: AppState = "active";
  private since = 0;

  constructor(private drone: GuardedDrone, private now: () => number = () => Date.now()) {}

  change(next: AppState) {
    // blur after hidden, or background → leaving → active on the way back: nothing new before "active"
    if (next === this.state || (next !== "active" && DEPTH[next] < DEPTH[this.state])) return;
    if (this.state === "active") this.since = this.now();
    this.state = next;
    if (next === "active") return this.back();
    const { flight, indoor, killing } = this.drone.view();
    if (!flight || flight.arm !== ArmState.ARMED || killing || flight.input === InputSource.ELRS) return;
    const inAir = !!(flight.flags & FF.IN_AIR);
    if (!indoor) {
      if (inAir) this.hover();
    } else if (next !== "inactive") this.leave(inAir);
    else if (inAir) this.pause(flight.auto);
    else this.drone.order(OP.DISARM)();
  }

  private back() {
    this.drone.mute(false);
    this.drone.awayFor(this.now() - this.since);
  }

  private pause(auto: number) {
    this.drone.takeAway();
    if (auto === AutoAction.NONE) this.drone.holdOnce();
  }

  private hover() {
    this.drone.takeAway();
    this.repeat(() => {
      const { flight, killing } = this.drone.view();
      if (this.state !== "active" && !killing && (flight?.auto === AutoAction.NONE || flight?.auto === AutoAction.HOLD)) this.drone.holdOnce();
    });
  }

  private leave(inAir: boolean) {
    // On the ground LAND too: a take-off may have begun after the last FLIGHT frame. The one that does not apply is
    // refused by the drone.
    const orders = inAir ? [this.drone.order(OP.LAND)] : [this.drone.order(OP.DISARM), this.drone.order(OP.LAND)];
    this.repeat(() => { if (!this.drone.view().killing) orders.forEach((o) => o()); });
    if (inAir) this.drone.takeAway();
  }

  /** now and twice more; in the background silence after the last one */
  private repeat(write: () => void) {
    write();
    for (let i = 1; i < REPEATS; i++) setTimeout(write, i * REPEAT_MS);
    setTimeout(() => { if (this.state === "background") this.drone.mute(true); }, (REPEATS - 1) * REPEAT_MS);
  }
}

export const guardFlight = (drone: GuardedDrone, life: AppLife) => {
  const guard = new FlightGuard(drone);
  return life((s) => guard.change(s));
};
