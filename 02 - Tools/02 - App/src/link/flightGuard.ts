/**
 * What the app does with the drone when the pilot can no longer see or touch it (HANDOVER_INDOOR.md, A2).
 *
 *   indoors    in the air                                            armed on the ground
 *  inactive    sticks to neutral, HOLD three times                   DISARM
 *  background  LAND, sticks to neutral, LAND twice more,             DISARM three times
 *              then no RC and no HEARTBEAT: silence is the back-up
 *
 * LAND goes first: a phone may stop the page right after the event, and a LAND without fresh RC has neutral sticks after
 * 0.25 s anyway. Its three copies have the same seq: the drone executes one. Coming back gives no control: the pilot
 * takes it (controlLease.ts).
 *
 * Outdoors, in the air, in both cases: sticks to neutral and HOLD at once (decision of the owner, 2026-12-25). In the
 * background silence follows, and with it the failsafe set in the drone. The sticks give control back, without a button.
 * Each HOLD is a new order: one that overtakes the neutral RC in the write queue is cancelled by the drone, because the
 * sticks it knows are still moved. On the ground nothing: the drone disarms by itself when the app is silent.
 *
 * The hover is temporary (decision of the owner, 2026-12-25): covered for longer than fsHoverTime, indoors or outdoors,
 * the app orders LAND. In the background outdoors the drone does it by itself, after the same time of silence.
 *
 * On the tuning stand, indoors or outdoors: DISARM three times, the drone hangs there.
 *
 * It does nothing with the ELRS radio in control (the firmware would execute a LAND or HOLD of the app even then), and
 * nothing while a KILL is under way. HOLD is sent only if the drone reports no automatic action, or flies a program: it would end a landing.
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
  /** longest hover without the pilot, s */
  readonly hoverTimeS: number;
  holdOnce(): void;
  /** takes back the orders that `op` makes pointless; returns the function that writes it, always with the same seq */
  order(op: typeof OP.LAND | typeof OP.DISARM): () => void;
  /** no RC and no HEARTBEAT */
  mute(on: boolean): void;
}

export class FlightGuard {
  private state: AppState = "active";
  private since = 0;
  private landTimer: ReturnType<typeof setTimeout> | undefined;

  constructor(private drone: GuardedDrone, private now: () => number = () => Date.now()) {}

  change(next: AppState) {
    // blur after hidden, or background → inactive → active on the way back: nothing new before "active"
    if (next === this.state || (this.state === "background" && next === "inactive")) return;
    if (this.state === "active") this.since = this.now();
    this.state = next;
    clearTimeout(this.landTimer);
    if (next === "active") return this.back();
    const { flight, indoor, killing } = this.drone.view();
    if (!flight || flight.arm !== ArmState.ARMED || killing || flight.input === InputSource.ELRS) return;
    const inAir = !!(flight.flags & FF.IN_AIR);
    if (flight.auto === AutoAction.STAND) return this.stopStand();
    if (!indoor) {
      if (inAir) this.hover();
    } else if (next === "background") this.leave(inAir);
    else if (inAir) this.hover();
    else this.drone.order(OP.DISARM)();
  }

  private back() {
    this.drone.mute(false);
    this.drone.awayFor(this.now() - this.since);
  }

  private stopStand() {
    const stop = this.drone.order(OP.DISARM);
    this.repeat(() => { if (!this.drone.view().killing) stop(); });
  }

  private hover() {
    this.drone.takeAway();
    this.repeat(() => {
      const { flight, indoor, killing } = this.drone.view();
      const wanted = indoor ? this.state === "inactive" : this.state !== "active";   // indoors the background lands: no HOLD after LAND
      if (wanted && !killing && (flight?.auto === AutoAction.NONE || flight?.auto === AutoAction.HOLD || flight?.auto === AutoAction.GUIDED)) this.drone.holdOnce();
    });
    if (this.state === "inactive") this.landTimer = setTimeout(() => this.landAfterHover(), this.drone.hoverTimeS * 1000);
  }

  /** Still covered: LAND, unless the drone already lands, returns or is down, or the radio has control */
  private landAfterHover() {
    const { flight, killing } = this.drone.view();
    if (!flight || killing || flight.arm !== ArmState.ARMED || !(flight.flags & FF.IN_AIR) || flight.input === InputSource.ELRS) return;
    if (flight.auto !== AutoAction.NONE && flight.auto !== AutoAction.HOLD) return;
    const land = this.drone.order(OP.LAND);
    this.repeat(() => { if (this.state !== "active" && !this.drone.view().killing) land(); });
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
