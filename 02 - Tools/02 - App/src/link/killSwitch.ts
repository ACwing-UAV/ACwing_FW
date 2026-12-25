/**
 * The motor stop, from the finger to the drone (HANDOVER_INDOOR.md, A5).
 *
 *  - link up: KILL every KILL_EVERY_MS until its ACK or a FLIGHT frame that says "disarmed", for KILL_SEND_MS at most;
 *  - link down: it waits, and is the first frame when the link is writable again. Too late after KILL_WAIT_MS: dropped,
 *    and the app says so.
 *
 * Sequence numbers. The firmware answers a repeated (op, seq) from its ACK cache without executing it again: all the
 * frames of one KILL carry the same seq, so a repetition that arrives late does nothing. Two cases need a new one:
 *  - an answer that is not OK (BUSY): the cache would repeat that answer and never execute the KILL;
 *  - a new link: the KILL must be executed again if the drone was not reached before.
 *
 * Pure module: no DOM; the link, the clock and the sequence numbers come from the owner (Drone).
 */
export const KILL_EVERY_MS = 40;
export const KILL_SEND_MS = 5000;
export const KILL_WAIT_MS = 10_000;
/** A FLIGHT frame (10 Hz) received earlier than this after the first KILL may be older than an ARM sent just before. */
export const KILL_TRUST_FLIGHT_MS = 200;

/** until: when it is given up (Date.now()), for the countdown */
export type KillState = { phase: "idle" } | { phase: "sending" | "waiting"; until: number };
/** stopped: the drone has confirmed. noAnswer: sent for KILL_SEND_MS without an answer. notSent: the link did not come
 *  back. cancelled: by the pilot. */
export type KillEnd = "stopped" | "noAnswer" | "notSent" | "cancelled";

export interface KillPort {
  /** writes one KILL frame on the open link */
  write(seq: number): void;
  nextSeq(): number;
  changed(state: KillState): void;
  ended(how: KillEnd): void;
}

const IDLE: KillState = { phase: "idle" };

export class KillSwitch {
  private state: KillState = IDLE;
  private seq = 0;
  private firstSentAt = 0;
  /** end of the wait for the link; kept if the link closes again, so that a KILL never gets older than KILL_WAIT_MS */
  private waitUntil = 0;
  private timer: ReturnType<typeof setInterval> | undefined;

  constructor(private port: KillPort, private now: () => number = () => Date.now()) {}

  get active() { return this.state.phase !== "idle"; }
  /** until when the link should still be looked for, 0 = no KILL is waiting */
  get waitingUntil() { return this.state.phase === "waiting" ? this.state.until : 0; }

  /** Pressed again while it is active, it goes on as it is. */
  press(linkUp: boolean) {
    if (this.active) return;
    this.waitUntil = 0;
    this.timer = setInterval(() => this.tick(), KILL_EVERY_MS);
    if (linkUp) this.send();
    else this.wait();
  }

  /** the link can be written to: before the session starts, and before the notifications if the platform allows it */
  linkUp() {
    if (this.state.phase === "waiting") this.send();
  }

  linkDown() {
    if (this.state.phase === "sending") this.wait();
  }

  ack(seq: number, ok: boolean) {
    if (this.state.phase !== "sending" || seq !== this.seq) return;
    if (ok) this.end("stopped");
    else this.seq = this.port.nextSeq();
  }

  flight(disarmed: boolean) {
    if (disarmed && this.state.phase === "sending" && this.now() - this.firstSentAt >= KILL_TRUST_FLIGHT_MS) this.end("stopped");
  }

  /** By the pilot: "Cancel stop" or Disconnect. */
  cancel() {
    if (this.active) this.end("cancelled");
  }

  /** The session ended without the link. */
  giveUp() {
    if (this.active) this.end("notSent");
  }

  private send() {
    this.seq = this.port.nextSeq();
    this.firstSentAt = this.now();
    this.set({ phase: "sending", until: this.firstSentAt + KILL_SEND_MS });
    this.port.write(this.seq);
  }

  private wait() {
    this.waitUntil ||= this.now() + KILL_WAIT_MS;
    this.set({ phase: "waiting", until: this.waitUntil });
  }

  private tick() {
    if (this.state.phase === "idle") return;
    if (this.now() >= this.state.until) return this.end(this.state.phase === "sending" ? "noAnswer" : "notSent");
    if (this.state.phase === "sending") this.port.write(this.seq);
  }

  private end(how: KillEnd) {
    clearInterval(this.timer);
    this.set(IDLE);
    this.port.ended(how);
  }

  private set(state: KillState) {
    this.state = state;
    this.port.changed(state);
  }
}
