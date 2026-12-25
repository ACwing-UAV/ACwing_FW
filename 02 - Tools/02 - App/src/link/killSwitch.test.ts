import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { KILL_EVERY_MS, KILL_SEND_MS, KILL_WAIT_MS, KillSwitch, type KillEnd, type KillState } from "./killSwitch";
import { Drone, RECONNECT_MS } from "./drone";
import { neutral } from "./rcGate";
import { STUCK_MS } from "./writeLane";
import { SimTransport } from "../sim/simTransport";
import { ArmState, FT, OP } from "../protocol/ids";

const run = (ms: number) => vi.advanceTimersByTimeAsync(ms);
beforeEach(() => { vi.useFakeTimers(); });
afterEach(() => { vi.useRealTimers(); });

describe("KillSwitch", () => {
  function setup() {
    const seqs: number[] = [], ends: KillEnd[] = [], states: KillState[] = [];
    let seq = 10;
    const k = new KillSwitch({ write: (s) => seqs.push(s), nextSeq: () => ++seq, changed: (s) => states.push(s), ended: (e) => ends.push(e) });
    return { k, seqs, ends, states };
  }

  it("link up: at once, then every 40 ms with the same seq, until the ACK", async () => {
    const { k, seqs, ends } = setup();
    k.press(true);
    expect(seqs).toEqual([11]);
    await run(3 * KILL_EVERY_MS);
    expect(seqs).toEqual([11, 11, 11, 11]);
    k.ack(10, true);                                   // the answer to another KILL
    expect(ends).toEqual([]);
    k.ack(11, true);
    await run(1000);
    expect(seqs).toHaveLength(4);
    expect(ends).toEqual(["stopped"]);
    expect(k.active).toBe(false);
  });

  it("an answer that is not OK: goes on with a new seq (the drone would repeat the cached answer)", async () => {
    const { k, seqs } = setup();
    k.press(true);
    k.ack(11, false);
    await run(KILL_EVERY_MS);
    expect(seqs).toEqual([11, 12]);
  });

  it("a FLIGHT frame that says disarmed ends it, but not one that may be older than the KILL", async () => {
    const { k, ends } = setup();
    k.press(true);
    await run(100);
    k.flight(true);
    expect(ends).toEqual([]);
    await run(120);
    k.flight(false);
    expect(ends).toEqual([]);
    k.flight(true);
    expect(ends).toEqual(["stopped"]);
  });

  it("no answer: 5 s and no more", async () => {
    const { k, seqs, ends } = setup();
    k.press(true);
    await run(KILL_SEND_MS + 1000);
    expect(ends).toEqual(["noAnswer"]);
    expect(seqs).toHaveLength(KILL_SEND_MS / KILL_EVERY_MS);
  });

  it("link down: waits, is sent when the link takes writes; pressed again it does not start over", async () => {
    const { k, seqs, states } = setup();
    const t0 = Date.now();
    k.press(false);
    await run(3000);
    k.press(false);
    expect(seqs).toEqual([]);
    expect(states.at(-1)).toEqual({ phase: "waiting", until: t0 + KILL_WAIT_MS });
    k.linkUp();
    expect(seqs).toHaveLength(1);
  });

  it("link down for 10 s: dropped, and not sent later", async () => {
    const { k, seqs, ends } = setup();
    k.press(false);
    await run(KILL_WAIT_MS + 100);
    k.linkUp();
    await run(1000);
    expect(ends).toEqual(["notSent"]);
    expect(seqs).toEqual([]);
  });

  it("the link closes while it is being sent: it waits, then goes on with a new seq; closing again gives no more time", async () => {
    const { k, seqs, ends } = setup();
    k.press(true);
    k.linkDown();
    await run(6000);
    expect(seqs).toEqual([11]);
    k.linkUp();
    expect(seqs).toEqual([11, 12]);
    k.linkDown();
    await run(3900);
    expect(ends).toEqual([]);
    await run(200);
    expect(ends).toEqual(["notSent"]);
  });
});

/** every write that reaches the link, in order */
class Spy extends SimTransport {
  ops: { op: number; seq: number; t: number }[] = [];
  async write(b: Uint8Array) {
    this.ops.push({ op: b[0], seq: b[1], t: Date.now() });
    return super.write(b);
  }
  get kills() { return this.ops.filter((o) => o.op === OP.KILL); }
}

describe("motor stop on the simulator", () => {
  type Peek = { armed: boolean };
  let d: Drone, link: Spy, ends: KillEnd[];
  const armed = () => (link.drone as unknown as Peek).armed;
  const start = async (p: Promise<unknown>, ms: number) => { await Promise.all([p, run(ms)]); };
  beforeEach(async () => {
    link = new Spy("indoor");
    d = new Drone();
    ends = [];
    d.onKillEnd((e) => ends.push(e));
    await d.connect(link);
    d.setRc(neutral(0));
    await run(300);
    await start(d.arm(), 200);
    await start(d.takeoff(1), 3000);
    link.ops = [];
  });
  afterEach(async () => { await d.disconnect(); });

  it("in the air: motors off at once, confirmed, and no KILL after the confirmation", async () => {
    d.kill();
    await run(60);
    expect(armed()).toBe(false);
    await run(500);
    expect(ends).toEqual(["stopped"]);
    expect(new Set(link.kills.map((k) => k.seq)).size).toBe(1);
    expect(link.kills.length).toBeLessThanOrEqual(3);
    expect(d.getSnapshot().kill.phase).toBe("idle");
  });

  it("a write that never returns delays it by STUCK_MS at most", async () => {
    await run(20);
    link.stuckWrites = 1;
    await run(45);                                                  // an RC frame has just got stuck
    expect(link.stuckWrites).toBe(0);
    d.kill();
    await run(STUCK_MS + 20);
    expect(armed()).toBe(false);
  });

  it("not tied to the RC gate: the page may have stopped drawing", async () => {
    d.setRc(null);
    d.kill();
    await run(60);
    expect(armed()).toBe(false);
  });

  it("an ARM without an answer is not repeated after the KILL, and no ARM or LAUNCH starts while it is active", async () => {
    link.ops = [];
    link.stuckWrites = 1;
    const refused = d.arm().catch((e: unknown) => e);
    d.kill();
    expect(await d.arm().catch((e: unknown) => e)).toMatchObject({ result: "superseded" });
    expect(await d.launch().catch((e: unknown) => e)).toMatchObject({ result: "superseded" });
    expect(await refused).toMatchObject({ result: "superseded" });
    await run(3000);
    expect(link.ops.filter((o) => o.op === OP.ARM || o.op === OP.LAUNCH).length).toBeLessThanOrEqual(1);   // the first, written before the KILL
    expect(armed()).toBe(false);
  });

  it("armed again after a KILL: no late frame stops it", async () => {
    d.kill();
    await run(4000);                                                // it has fallen and landed
    link.ops = [];
    await start(d.arm(), 200);
    await run(3000);
    expect(link.kills).toEqual([]);
    expect(armed()).toBe(true);
  });

  it("pressed while the link is down: the first frame of the new link, before the session starts", async () => {
    link.outage(2500);
    await run(500);
    link.ops = [];
    d.kill();
    expect(d.getSnapshot().kill.phase).toBe("waiting");
    await run(3200);
    expect(link.ops[0].op).toBe(OP.KILL);
    expect(armed()).toBe(false);
    expect(ends).toEqual(["stopped"]);
    expect(d.getSnapshot().link).toBe("connected");
  });

  it("the link closes while KILL is being sent: it goes on after the reconnection", async () => {
    link.stuckWrites = 1000;
    d.kill();
    await run(300);
    link.outage(1000);
    link.stuckWrites = 0;
    await run(1600);
    expect(armed()).toBe(false);
    expect(ends).toEqual(["stopped"]);
  });

  it("the search for the link lasts 10 s from the KILL instead of 5 s from the loss", async () => {
    link.outage(12_000);
    await run(4000);
    d.kill();
    await run(RECONNECT_MS);                                        // 9 s after the loss
    expect(d.getSnapshot().link).toBe("reconnecting");
    await run(3600);
    expect(d.getSnapshot().link).toBe("connected");
    expect(armed()).toBe(false);
  });

  it("the link does not come back: says so, once, and the session ends", async () => {
    link.outage(60_000);
    await run(1000);
    d.kill();
    await run(KILL_WAIT_MS + 500);
    expect(ends).toEqual(["notSent"]);
    expect(d.getSnapshot().dropped).not.toBeNull();
    expect(d.getSnapshot().link).toBe("idle");
  });

  it("Cancel stop: the session goes on without it. Disconnect: nothing is sent any more", async () => {
    link.outage(1500);
    d.kill();
    d.cancelKill();
    link.ops = [];
    await run(3000);
    expect(link.kills).toEqual([]);
    expect(d.getSnapshot().link).toBe("connected");
    expect(armed()).toBe(true);
    link.outage(1500);
    d.kill();
    await d.disconnect();
    link.ops = [];
    await run(3000);
    expect(link.ops).toEqual([]);
    expect(ends).toEqual(["cancelled", "cancelled"]);
  });

  it("without a session: not sent, said at once", async () => {
    await d.disconnect();
    d.kill();
    expect(ends).toEqual(["notSent"]);
    expect(d.getSnapshot().kill.phase).toBe("idle");
  });

  it("DISARMED in the telemetry is enough when the ACK is lost", async () => {
    const drain = link.drone.drain.bind(link.drone);
    link.drone.drain = () => drain().filter((f) => f[2] !== FT.ACK);
    d.kill();
    await run(600);
    expect(ends).toEqual(["stopped"]);
    expect(d.getSnapshot().flight?.arm).toBe(ArmState.DISARMED);
  });
});
