/**
 * The time that the app writes in RC and HEARTBEAT (HANDOVER_FW.md §6). The drone compares the time between two frames
 * with the time between their arrivals, and so sees a frame that was held in the phone or in the radio.
 *
 * One byte: 1..255 in steps of 10 ms, round again after 2.55 s. 0 means "no time" and is never sent.
 *
 * The clock never goes back: a step back would make every later frame look old. performance.now() is steady but may
 * stand still while the phone sleeps; the wall clock counts the sleep but the system can set it. So: the steady one,
 * moved forward when the wall clock is well ahead. A step forward does no harm: the drone takes the frame as fast.
 *
 * Pure module: the clocks are injected.
 */
export const STEP_MS = 10;
export const STEPS = 255;
/** the wall clock is this far ahead: the phone has slept */
const SLEPT_MS = 500;

export const timeByte = (ms: number) => (Math.floor(ms / STEP_MS) % STEPS) + 1;

export class AppClock {
  private ahead: number;
  constructor(private steady: () => number = () => performance.now(), private wall: () => number = () => Date.now()) {
    this.ahead = wall() - steady();             // from the wall clock: the page loaded again goes on with the same time
  }

  now() {
    const ahead = this.wall() - this.steady();
    if (ahead - this.ahead > SLEPT_MS) this.ahead = ahead;
    return this.steady() + this.ahead;
  }

  byte() {
    return timeByte(this.now());
  }
}

export const appClock = new AppClock();
