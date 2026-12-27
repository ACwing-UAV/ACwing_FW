import { readFileSync } from "node:fs";
import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { drone } from "../link/drone";
import { AckResult, FwPhase, OP, Reason } from "../protocol/ids";
import { decodeFw, encodeFw } from "../protocol/messages";
import { WriteLane } from "../link/writeLane";
import { Cmd } from "../protocol/commands";
import { demoImage } from "../sim/simFirmware";
import type { SimDrone } from "../sim/simDrone";
import { SimTransport, lastSimDrone } from "../sim/simTransport";
import { FwError, blockCommand } from "./client";
import { parseImage } from "./image";
import { fwSession, fwTimes, running } from "./session";

const wait = (ms: number) => new Promise((r) => setTimeout(r, ms));
async function until(fn: () => boolean, ms = 20000) {
  const t0 = Date.now();
  while (!fn()) {
    if (Date.now() - t0 > ms) throw new Error(`timeout, ${JSON.stringify(fwSession.get().run)}`);
    await wait(10);
  }
}
const step = () => fwSession.get().run.step;
const ended = () => !running(fwSession.get().run);
const error = () => {
  const r = fwSession.get().run;
  return r.step === "failed" ? r.error.kind : null;
};

async function connect() {
  const t = new SimTransport("indoor", 200);
  Object.assign(t.drone.firmware, { offS: 0.6, trialS: 0.6 });
  await drone.connect(t);
  await until(() => !!drone.getSnapshot().caps);
  return t;
}
const sim = () => lastSimDrone() as SimDrone;
const received = () => (sim().firmware as unknown as { data: Uint8Array }).data;

beforeEach(() => { fwTimes.retryMs = 100; });
afterEach(async () => {
  fwSession.cancel();
  await until(ended);
  fwSession.close();
  await drone.disconnect();
  fwTimes.stuckMs = 90_000;
  fwTimes.restartMs = 240_000;
});

describe("the file", () => {
  it("version, board, hash; what follows the signature is not sent", () => {
    const f = demoImage([1, 2, 300]);
    const more = new Uint8Array(f.length + 50);
    more.set(f);
    const m = parseImage(more);
    expect(m).toMatchObject({ version: "1.2.300", board: "aa4e9394" });
    expect(m.data).toEqual(f);
    expect(m.id).toHaveLength(16);
  });
  it("another file, or a cut one", () => {
    const f = demoImage();
    const kind = (b: Uint8Array) => { try { parseImage(b); return "good"; } catch (e) { return (e as FwError).kind; } };
    expect(kind(new Uint8Array(0))).toBe("notFirmware");
    expect(kind(new TextEncoder().encode("hello, this is not a firmware at all"))).toBe("notFirmware");
    expect(kind(f.subarray(0, f.length - 1))).toBe("damaged");
    expect(kind(f.subarray(0, 5000))).toBe("damaged");
    expect(kind(f.subarray(0, 40))).toBe("damaged");
  });
  it("the FW frame has the layout of proto_v2.h", () => {
    const m = { phase: 2, error: 0, confirmed: true, progress: 100, chunk: 238, room: 6144, next: 70000, size: 245615, max: 0xa0000, board: "aa4e9394", id: "0102030405060708", run: "1112131415161718" };
    const b = encodeFw(m);
    expect(b).toHaveLength(39);
    expect(decodeFw(b)).toEqual(m);
    const h = readFileSync("../../00 - FC_FW/App/telemetry/proto_v2.h", "utf-8");
    if (h.includes("pv2_fw_t")) expect(h).toMatch(/sizeof\(pv2_fw_t\)\s*==\s*39/);     // the firmware is another PR
  });
});

describe("WriteLane: a block never delays anything", () => {
  it("KILL, commands and RC go first; the block is resolved when written, or when the link closes", async () => {
    const out: number[] = [];
    let end: () => void = () => undefined;
    const lane = new WriteLane((b) => { out.push(b[0]); return new Promise((r) => { end = r; }); });
    lane.push(Cmd.hold(1));
    let done = 0;
    void lane.writeBlock(blockCommand(0, new Uint8Array(10))).then(() => done++);
    lane.push(Cmd.rc(0, { throttle: 0, yaw: 0, pitch: 0, roll: 0, buttons: 0 }));
    lane.push(Cmd.kill(2));
    for (let i = 0; i < 4; ++i) { end(); await wait(1); }
    expect(out).toEqual([OP.HOLD, OP.KILL, OP.RC, OP.FW_DATA]);
    expect(done).toBe(1);
    void lane.writeBlock(blockCommand(0, new Uint8Array(10))).then(() => done++);
    lane.close();
    await wait(1);
    expect(done).toBe(2);
  });
});

describe("update over Bluetooth", () => {
  it("sends, restarts, waits for the confirmation; the drone has every byte and the new version", async () => {
    await connect();
    const f = demoImage([0, 99, 1]);
    fwSession.load("new.signed.bin", f);
    const seen: string[] = [];
    const off = fwSession.subscribe(() => { if (seen.at(-1) !== step()) seen.push(step()); });
    await fwSession.overBluetooth();
    off();
    expect(fwSession.get().run).toEqual({ step: "done", version: "0.99.1" });
    expect(seen).toEqual(["erase", "send", "check", "restart", "confirm", "done"]);
    expect(received()).toEqual(f);
    await until(() => drone.getSnapshot().caps?.fw.join(".") === "0.99.1");
  }, 30000);

  it("blocks lost on the way are sent again", async () => {
    await connect();
    sim().firmware.loss = 0.03;
    const f = demoImage([0, 99, 0], 30_000);
    fwSession.load("x", f);
    void fwSession.overBluetooth();
    await until(() => step() === "restart" || ended(), 25000);
    expect(step()).toBe("restart");
    expect(received()).toEqual(f);
    await until(ended);
  }, 40000);

  it("the phone loses the drone half way: it goes on from there, without a new erase and without an alarm", async () => {
    const t = await connect();
    const f = demoImage([0, 99, 0], 300_000);
    fwSession.load("x", f);
    void fwSession.overBluetooth();
    await until(() => { const r = fwSession.get().run; return r.step === "send" && r.part > 0.2; });
    t.outage(6500);                                           // longer than RECONNECT_MS
    await until(() => { const r = fwSession.get().run; return r.step === "send" && r.waiting; });
    await wait(5500);
    expect(drone.getSnapshot().link).toBe("reconnecting");
    await until(ended, 25000);
    expect(step()).toBe("done");
    expect(received()).toEqual(f);
    expect(drone.getSnapshot().dropped).toBeNull();
  }, 60000);

  it("cancel: the drone is free again, and takes another file", async () => {
    await connect();
    fwSession.load("x", demoImage([0, 99, 0], 300_000));
    void fwSession.overBluetooth();
    await until(() => step() === "send");
    await expect(drone.setParam("takeoffAlt", 1)).rejects.toMatchObject({ result: AckResult.REJECTED, reason: Reason.FW_UPDATE });
    fwSession.cancel();
    await until(ended);
    expect(step()).toBe("idle");
    await drone.setParam("takeoffAlt", 1);
    fwSession.load("y", demoImage([0, 99, 2], 20_000));
    await fwSession.overBluetooth();
    expect(fwSession.get().run).toEqual({ step: "done", version: "0.99.2" });
  }, 40000);

  it("refused: file for another board, drone armed, bad check, firmware without updates", async () => {
    await connect();
    const attempt = async (f: Uint8Array) => {
      fwSession.load("x", f);
      await fwSession.overBluetooth();
      return error();
    };
    expect(await attempt(demoImage([0, 99, 0], 5000, "01020304"))).toBe("wrongBoard");
    expect(await attempt(demoImage([0, 99, 0], 700_000))).toBe("tooLong");
    await drone.arm();
    expect(await attempt(demoImage([0, 99, 0], 5000))).toBe("refused");
    expect(fwSession.get().run).toMatchObject({ error: { reason: Reason.ARMED }, restarted: false });
    await drone.disarm();
    sim().firmware.badCheck = true;
    expect(await attempt(demoImage([0, 99, 0], 5000))).toBe("image");
    sim().firmware.command = () => [AckResult.UNSUPPORTED, 0];
    expect(await attempt(demoImage([0, 99, 0], 5000))).toBe("unsupported");
  }, 30000);

  it("the old firmware is still there, or came back", async () => {
    await connect();
    sim().firmware.outcome = "notStarted";
    fwSession.load("x", demoImage([0, 99, 0], 5000));
    await fwSession.overBluetooth();
    expect(fwSession.get().run).toMatchObject({ step: "failed", restarted: true, error: { kind: "notStarted" } });
    sim().firmware.outcome = "wentBack";
    await fwSession.overBluetooth();
    expect(error()).toBe("wentBack");
  }, 40000);

  it("no way back to the drone: it says so", async () => {
    const t = await connect();
    fwTimes.stuckMs = 1500;
    fwSession.load("x", demoImage([0, 99, 0], 300_000));
    void fwSession.overBluetooth();
    await until(() => step() === "send");
    t.outage(60_000);
    await until(ended);
    expect(["offline", "timeout"]).toContain(error());
  }, 30000);
});

describe("update over USB (simulated port)", () => {
  it("goes through, next to the Bluetooth session", async () => {
    await connect();
    const f = demoImage([0, 99, 3]);
    fwSession.load("x", f);
    await fwSession.overUsb(true);
    expect(fwSession.get().run).toEqual({ step: "done", version: "0.99.3" });
    expect(received()).toEqual(f);
    expect(sim().firmware.busy).toBe(false);
  }, 30000);
});

it("the phases have the numbers of the firmware", () => {
  expect([FwPhase.IDLE, FwPhase.RECEIVING, FwPhase.READY, FwPhase.FAILED]).toEqual([0, 2, 4, 6]);
});
