/**
 * "Try in the simulator": a drone of its own, simulated, with the same link, commands and Runner as the real one. The drone that
 * is connected knows nothing of it.
 */
import { Drone } from "../link/drone";
import { neutral } from "../link/rcGate";
import { AutoAction, FF, FlightMode } from "../protocol/ids";
import { SimTransport } from "../sim/simTransport";
import type { Program } from "./program";
import { Runner } from "./runner";

const wait = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));
const LIMIT_MS = 15_000;
/** TAKEOFF of the firmware goes no lower; the program then goes down to its height */
export const TAKEOFF_MIN = 0.5;

export class Tryout {
  readonly drone = new Drone(null);
  private runner: Runner | null = null;
  private closed = false;

  constructor(private program: Program, private o: { heightM: number; radiusM: number; indoor: boolean; /** height limit, as on the real drone */ top: number }, private changed: (r: Runner) => void) {}

  /** rejects when the simulated drone does not take off */
  async start() {
    const d = this.drone, end = Date.now() + LIMIT_MS;
    const until = async (ok: () => unknown) => {
      while (!this.closed && !(await ok())) {
        if (Date.now() > end) throw new Error("the simulated drone does not take off");
        await wait(100);
      }
    };
    await d.connect(new SimTransport(this.o.indoor ? "indoor" : "outdoor", 200, true));
    if (this.closed) return this.close();
    d.setRc(neutral(0));
    await until(() => d.getSnapshot().caps && d.getSnapshot().flight);
    if (this.closed) return;
    await d.setParam(this.o.indoor ? "gfCeiling" : "gfMaxAlt", this.o.top);
    await d.setMode(FlightMode.POS_HOLD);
    await until(() => d.arm().then(() => true, () => false));      // its checks take a moment after the start
    if (this.closed) return;
    await d.takeoff(Math.max(TAKEOFF_MIN, this.o.heightM));
    await until(() => { const f = d.getSnapshot().flight; return f && f.flags & FF.IN_AIR && f.auto === AutoAction.NONE && f.altRelM > 0.3; });
    if (this.closed) return;
    this.runner = new Runner(d, this.program, this.o.radiusM);
    this.changed(this.runner);
    await this.runner.start();
  }

  async close() {
    this.closed = true;
    this.runner?.stop();
    await this.drone.disconnect();
  }
}
