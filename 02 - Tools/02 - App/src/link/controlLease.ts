/**
 * Who has control after an interruption (HANDOVER_INDOOR.md, A3): never the app by itself.
 *
 * Indoors, with the drone in the air, the pilot loses control when
 *  - the app was silent for more than SILENCE_MS (page not drawn, app covered), or the link was opened again;
 *  - the drone says that it missed the app (FLIGHT.failsafe, APP_LINK), whatever the app believes;
 *  - the app was covered (flightGuard.ts).
 * From then on no RC goes out, only HEARTBEAT, until "Resume control": SET_MODE with the mode the drone reports. That
 * command ends a LAND, a HOLD and a failsafe action in the firmware of today and with F8 (where RC alone does not).
 * Only its ACK gives RC back.
 *
 * Meanwhile the drone must not be left without orders: today it ends a HOLD of its short failsafe by itself as soon as
 * the link is back, and in ANGLE the last collective would stay. When it reports no automatic action, or flies a program, it gets a HOLD.
 * Never over a LAND, an RTH or a take-off, and only after HOLD_AFTER_MS of reports: the last frame received before the
 * interruption is old.
 *
 * It ends by itself when there is nothing to take back: landed, disarmed, ELRS radio in control, outdoor rules.
 * On the ground the drone is protected by the centred sticks of rcGate.ts.
 *
 * Pure module: no DOM; the link and the clock come from the owner (Drone).
 */
import { ArmState, AutoAction, FF, FS, InputSource } from "../protocol/ids";
import type { FlightMsg } from "../protocol/messages";

/** the app-link failsafe of the drone starts here */
export const SILENCE_MS = 1000;
/** how long the drone must have reported "no automatic action" before it gets a HOLD, and the pause between two */
export const HOLD_AFTER_MS = 300;
export const HOLD_EVERY_MS = 500;
/** a FLIGHT frame (10 Hz) older than this says nothing about now */
export const FLIGHT_FRESH_MS = 1000;

/** link: the link was interrupted. app: the app was covered or stopped. */
export type LeaseWhy = "link" | "app";
/** held: the app may send RC. waiting: the pilot has to take control back. resuming: SET_MODE sent, no answer yet.
 *  lostMs: how long it lasted, null = not known. */
export type LeaseState = { phase: "held" } | { phase: "waiting" | "resuming"; why: LeaseWhy; lostMs: number | null };

export interface LeasePort {
  /** indoor rules (flightArea); null = the drone has not said it yet */
  indoor(): boolean | null;
  hold(): void;
  changed(s: LeaseState): void;
  /** the drone reached the ground before the pilot took control back */
  landed(): void;
}

const HELD: LeaseState = { phase: "held" };
const airborne = (f: FlightMsg) => f.arm === ArmState.ARMED && !!(f.flags & FF.IN_AIR);
const byRadio = (f: FlightMsg) => f.input === InputSource.ELRS;

/** an interruption takes control away only here */
export const leaseApplies = (f: FlightMsg | null, indoor: boolean): f is FlightMsg => !!f && indoor && airborne(f) && !byRadio(f);

export class ControlLease {
  private state: LeaseState = HELD;
  private f: FlightMsg | null = null;
  private flightAt = 0;
  private sentAt: number | null = null;
  /** a new link: a FLIGHT frame has to tell whether the drone flies, and CAPS where */
  private fresh: { lostMs: number | null } | null = null;
  /** it flies, but whether indoors is not known yet: no RC */
  private undecided = false;
  private idleSince: number | null = null;
  private heldAt = -Infinity;
  private turn = 0;

  constructor(private port: LeasePort, private now: () => number = () => Date.now()) {}

  get mayRc() {
    return this.state.phase === "held" && !this.undecided;
  }

  /** The drone hears the app again and its answer is current: "Resume" can work. */
  get canResume() {
    return this.state.phase === "waiting" && !!this.f && this.now() - this.flightAt <= FLIGHT_FRESH_MS && !(this.f.failsafe & FS.APP_LINK);
  }

  /** A session starts. lostMs: since the link closed, null = a new connection. */
  newLink(lostMs: number | null) {
    this.sentAt = null;
    this.fresh = { lostMs };
    this.interrupt("link", lostMs);          // flying when last heard: no RC before the drone has answered
  }

  /** Nothing was interrupted if the drone does not fly, or if somebody else has it. */
  interrupt(why: LeaseWhy, lostMs: number | null) {
    if (!leaseApplies(this.f, this.port.indoor() ?? true)) return;
    this.idleSince = null;
    this.turn++;
    this.to({ phase: "waiting", why, lostMs });
  }

  /** the app is back after this long */
  lasted(ms: number) {
    if (this.state.phase === "waiting" && this.state.why === "app") this.to({ ...this.state, lostMs: ms });
  }

  /** Called before each RC or HEARTBEAT: a gap that the drone has taken for a silent app. */
  beforeSend() {
    const t = this.now(), gap = this.sentAt === null ? 0 : t - this.sentAt;
    this.sentAt = t;
    if (gap > SILENCE_MS || gap < 0) this.interrupt("app", gap > 0 ? gap : null);   // < 0: the clock was set back
  }

  flight(f: FlightMsg) {
    this.f = f;
    this.flightAt = this.now();
    if (!airborne(f)) this.reachedGround();
    else if (byRadio(f)) this.release();
    else this.flying(f);
  }

  /** Takes control back with `setMode`, which resolves with the ACK. Rejects as it does: control is not back then. */
  async resume(setMode: (mode: number) => Promise<unknown>): Promise<boolean> {
    const waiting = this.state;
    if (!this.canResume || waiting.phase === "held") return false;
    const turn = ++this.turn;
    this.to({ ...waiting, phase: "resuming" });
    try {
      await setMode(this.f!.mode);
    } catch (e) {
      if (turn === this.turn) this.to(waiting);
      throw e;
    }
    if (turn !== this.turn) return false;    // interrupted again, landed, or somebody else took over
    this.release();
    return true;
  }

  /** end of the session */
  reset() {
    this.f = null;
    this.fresh = null;
    this.sentAt = null;
    this.release();
  }

  private flying(f: FlightMsg) {
    const indoor = this.port.indoor();
    if (indoor === false) return this.release();
    if (this.fresh) {
      this.undecided = indoor === null;
      if (indoor === null) return;
      const { lostMs } = this.fresh;
      this.fresh = null;
      if (this.state.phase === "held") this.interrupt("link", lostMs);
    }
    if (f.failsafe & FS.APP_LINK && this.state.phase === "held") this.interrupt("link", null);
    if (this.state.phase === "waiting") this.keepStill(f);
  }

  private keepStill(f: FlightMsg) {
    const t = this.now();
    if ((f.auto !== AutoAction.NONE && f.auto !== AutoAction.GUIDED) || f.failsafe & FS.APP_LINK) { this.idleSince = null; return; }
    this.idleSince ??= t;
    if (t - this.idleSince < HOLD_AFTER_MS || t - this.heldAt < HOLD_EVERY_MS) return;
    this.heldAt = t;
    this.port.hold();
  }

  private reachedGround() {
    const waited = this.state.phase !== "held";
    this.release();
    if (waited) this.port.landed();
  }

  private release() {
    this.fresh = null;
    this.undecided = false;
    if (this.state.phase === "held") return;
    this.turn++;
    this.to(HELD);
  }

  private to(s: LeaseState) {
    this.state = s;
    this.port.changed(s);
  }
}
