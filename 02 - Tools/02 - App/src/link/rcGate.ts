/**
 * No blind control (HANDOVER_INDOOR.md, A4). The link timer runs apart from the screen: with the page hidden or frozen
 * it kept sending the last stick position, and each of those frames restarted the silence timers of the drone.
 *
 * The gate opens only while the page draws and the inputs are read:
 *  - HEARTBEAT needs a frame drawn within GATE_MAX_AGE_MS;
 *  - RC needs that, and inputs read within the same time. The age is the time of the last READING, not of the last
 *    movement: a finger that holds still sends no event.
 * Closed means silence: the drone goes to neutral after 0.25 s and to its failsafe after 1 s.
 *
 * Reopening: after a stall up to STALL_RESUME_MS control goes on by itself (the drone did not reach its failsafe).
 * After a longer one the gate is "held": RC flows with neutral sticks until the real ones are at neutral.
 * Every source (touch, gamepad, keyboard) passes here, after they are merged.
 *
 * Pure module: no DOM, no timers, the clock is injected.
 */
import type { RcInput } from "../protocol/commands";

/** oldest drawing / reading of the inputs that still allows a frame; the drone calls RC stale at 250 ms */
export const GATE_MAX_AGE_MS = 200;
/** longest stall after which control resumes by itself; the app-link failsafe of the drone starts at 1 s */
export const STALL_RESUME_MS = 1000;
/** "centred": yaw, pitch, roll within 5 % and the throttle within 10 % of its neutral (a gamepad is never exactly 0) */
const CENTRE = 50;
const THR_CENTRE = 100;

/** Age on a wall clock. The wall clock counts the time the device slept; set back by the system, the age is unknown. */
const age = (now: number, then: number) => (now >= then ? now - then : Infinity);

export const neutral = (throttle: number): RcInput => ({ throttle, yaw: 0, pitch: 0, roll: 0, buttons: 0 });

export class RcGate {
  private drawnAt: number | null = null;
  private readAt: number | null = null;
  private last: RcInput | null = null;
  private neutralThr = 0;
  private holding = false;

  /** mayRelease: may a held gate give control back? Default: as soon as the sticks are centred. "Resume
   *  control" (controlLease.ts) calls hold() too: the first RC after it is neutral. */
  constructor(private now: () => number = () => Date.now(), private mayRelease: (centred: boolean) => boolean = (c) => c) {}

  /** RC is replaced by neutral sticks until the real ones are centred */
  get held() {
    return this.holding;
  }
  hold() {
    this.holding = true;
  }

  /** the page drew a frame */
  drawn() {
    const t = this.now();
    if (this.drawnAt !== null && age(t, this.drawnAt) > STALL_RESUME_MS) this.hold();
    this.drawnAt = t;
  }

  /** The inputs were read. neutralThr: throttle that neither climbs nor falls now (0; -1000 for a collective on the
   *  ground). null: no control screen any more. */
  read(rc: RcInput | null, neutralThr = 0) {
    const t = this.now();
    if (rc && this.readAt !== null && age(t, this.readAt) > STALL_RESUME_MS) this.hold();
    this.readAt = rc ? t : null;
    this.last = rc;
    this.neutralThr = neutralThr;
    if (rc && this.holding && this.mayRelease(this.centred(rc))) this.holding = false;
  }

  /** The pilot lost the grip: what is sent becomes neutral at once. Not a reading: it renews no age, releases no hold. */
  rest(neutralThr: number) {
    if (this.last) this.last = neutral(neutralThr);
    this.neutralThr = neutralThr;
  }

  private centred(rc: RcInput) {
    return [rc.yaw, rc.pitch, rc.roll].every((v) => Math.abs(v) <= CENTRE) && Math.abs(rc.throttle - this.neutralThr) <= THR_CENTRE;
  }

  /** are the inputs read last at rest? */
  get atRest() {
    return !this.last || this.centred(this.last);
  }

  private fresh(at: number | null) {
    return at !== null && age(this.now(), at) <= GATE_MAX_AGE_MS;
  }

  /** may a HEARTBEAT go out? */
  get open() {
    return this.fresh(this.drawnAt);
  }

  /** the RC frame to send now, null = send nothing */
  rc(): RcInput | null {
    if (!this.last || !this.open || !this.fresh(this.readAt)) return null;
    return this.holding ? neutral(this.neutralThr) : this.last;
  }
}
