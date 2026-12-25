import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Cmd } from "../protocol/commands";
import { ArmState, OP, Reason } from "../protocol/ids";
import { STUCK_MS, WriteLane } from "./writeLane";
import { Drone } from "./drone";
import { SimTransport } from "../sim/simTransport";
import { neutral } from "./rcGate";

const rc = (thr: number) => Cmd.rc(0, neutral(thr));

/** a link whose writes end when the test says so */
class Pipe {
  sent: Uint8Array[] = [];
  ends: { ok: () => void; fail: () => void }[] = [];
  lane = new WriteLane((b) => new Promise<void>((resolve, reject) => {
    this.sent.push(b);
    this.ends.push({ ok: resolve, fail: () => reject(new Error("busy")) });
  }));
  get ops() { return this.sent.map((b) => b[0]); }
  async end(how: "ok" | "fail" = "ok") { this.ends.shift()![how](); await vi.advanceTimersByTimeAsync(0); }
}

beforeEach(() => { vi.useFakeTimers(); });
afterEach(() => { vi.useRealTimers(); });

describe("WriteLane", () => {
  it("one write in flight; KILL, then LAND / DISARM, then commands in order, then RC", async () => {
    const p = new Pipe();
    p.lane.push(Cmd.heartbeat(0));
    p.lane.push(rc(0));
    p.lane.push(Cmd.hold(1));
    p.lane.push(Cmd.setMode(2, 1));
    p.lane.push(Cmd.land(3));
    p.lane.push(Cmd.disarm(4));
    p.lane.push(Cmd.kill(5));
    expect(p.ops).toEqual([OP.HEARTBEAT]);
    for (let i = 0; i < 6; i++) { await p.end(); expect(p.ends).toHaveLength(1); }
    expect(p.ops).toEqual([OP.HEARTBEAT, OP.KILL, OP.LAND, OP.DISARM, OP.HOLD, OP.SET_MODE, OP.RC]);
  });

  it("only the newest RC waits; a repeated command does not wait twice", async () => {
    const p = new Pipe();
    p.lane.push(rc(1));
    for (let i = 2; i <= 9; i++) p.lane.push(rc(i * 100));
    p.lane.push(Cmd.hold(7));
    p.lane.push(Cmd.hold(7));
    await p.end(); await p.end();
    expect(p.ops).toEqual([OP.RC, OP.HOLD, OP.RC]);
    expect(p.sent[2]).toEqual(rc(900));
    await p.end();
    expect(p.ends).toHaveLength(0);
  });

  it("a failed write lets the next one go", async () => {
    const p = new Pipe();
    p.lane.push(rc(1));
    p.lane.push(Cmd.kill(1));
    await p.end("fail");
    expect(p.ops).toEqual([OP.RC, OP.KILL]);
  });

  it("a write that never returns holds a KILL for STUCK_MS at most; its late answer changes nothing", async () => {
    const p = new Pipe();
    p.lane.push(Cmd.hold(1));
    p.lane.push(Cmd.kill(2));
    await vi.advanceTimersByTimeAsync(STUCK_MS - 1);
    expect(p.ops).toEqual([OP.HOLD]);
    await vi.advanceTimersByTimeAsync(1);
    expect(p.ops).toEqual([OP.HOLD, OP.KILL]);
    p.lane.push(rc(5));
    await p.end();                                                 // the HOLD returns now: the KILL is still in flight
    expect(p.ops).toEqual([OP.HOLD, OP.KILL]);
    await p.end();
    expect(p.ops).toEqual([OP.HOLD, OP.KILL, OP.RC]);
  });

  it("withdraw takes back what still waits; a closed lane sends nothing more", async () => {
    const p = new Pipe();
    p.lane.push(rc(1));
    p.lane.push(Cmd.kill(1));
    p.lane.push(Cmd.hold(2));
    p.lane.withdraw(new Set([OP.KILL]));
    await p.end();
    expect(p.ops).toEqual([OP.RC, OP.HOLD]);
    p.lane.push(Cmd.land(3));
    p.lane.close();
    await p.end();
    await vi.advanceTimersByTimeAsync(1000);
    expect(p.ops).toEqual([OP.RC, OP.HOLD]);
  });
});

describe("Drone on a link with writes that never return", () => {
  const T = 200;
  async function connected() {
    const link = new SimTransport("indoor");
    const d = new Drone();
    await d.connect(link);
    d.setRc(neutral(0));
    await vi.advanceTimersByTimeAsync(T);
    return { d, link };
  }

  it("commands still get through, one stuck write after the other", async () => {
    const { d, link } = await connected();
    link.stuckWrites = 2;
    let ok = false;
    void d.arm().then(() => { ok = true; });
    await vi.advanceTimersByTimeAsync(2 * STUCK_MS + 100);
    expect(link.stuckWrites).toBe(0);
    await vi.advanceTimersByTimeAsync(700);                        // the ARM itself was stuck: its repetition arrives
    expect(ok).toBe(true);
    await d.disconnect();
  });

  it("DISARM takes back an ARM, but not an RTH", async () => {
    const { d, link } = await connected();
    link.stuckWrites = 1;
    await vi.advanceTimersByTimeAsync(41);
    const arm = d.arm().catch((e: unknown) => e);
    const rth = d.rth().catch((e: unknown) => e);
    void d.disarm().catch(() => undefined);
    await vi.advanceTimersByTimeAsync(1500);
    expect(await arm).toMatchObject({ result: "superseded" });
    expect(await rth).toMatchObject({ reason: Reason.NO_GPS });     // it reached the drone
    expect(d.getSnapshot().flight?.arm).toBe(ArmState.DISARMED);
    await d.disconnect();
  });

  it("LAND takes back a HOLD that has no answer yet: its repetition would stop the landing", async () => {
    const { d, link } = await connected();
    link.stuckWrites = 1;
    await vi.advanceTimersByTimeAsync(41);                         // an RC frame is stuck, the commands wait
    const hold = d.hold().catch((e: unknown) => e);
    const land = d.land().catch((e: unknown) => e);
    await vi.advanceTimersByTimeAsync(1500);
    expect(await hold).toMatchObject({ result: "superseded" });
    expect(await land).toMatchObject({ result: 1 });               // on the ground: refused, but it was asked
    await d.disconnect();
  });
});
