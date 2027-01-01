/** The session over the cable: the same screens, no flight command. On the simulated drone. */
import { afterEach, describe, expect, it } from "vitest";
import { logsSession } from "../log/session";
import { AckResult, ArmState, CalType, FT, OP, Reason } from "../protocol/ids";
import { SimUsbTransport } from "../sim/simUsbTransport";
import { SimDrone } from "../sim/simDrone";
import { StreamParser } from "../protocol/frame";
import { Drone, drone } from "./drone";
import { GroundTransport, homePage, linkCarries, needsFlightLink } from "./groundLink";

const wait = (ms: number) => new Promise((r) => setTimeout(r, ms));
async function until(fn: () => boolean, ms = 5000) {
  const t0 = Date.now();
  while (!fn()) {
    if (Date.now() - t0 > ms) throw new Error("timeout");
    await wait(20);
  }
}

let port: SimUsbTransport, ops: number[];
/** the port, with a note of every opcode that is written to it */
async function connect(d: Drone) {
  port = new SimUsbTransport(new SimDrone("indoor"));
  ops = [];
  const parser = new StreamParser(), write = port.write.bind(port);
  port.write = async (b) => {
    for (const f of parser.push(b)) { expect(f.type).toBe(FT.CMD); ops.push(f.payload[0]); }
    return write(b);
  };
  await d.connect(new GroundTransport(port));
  await until(() => !!d.getSnapshot().caps && !!d.getSnapshot().flight && !!d.getSnapshot().checks && d.getSnapshot().params[70] !== undefined);
}

let d = drone;
afterEach(async () => { await logsSession.disconnectUsb(); await d.disconnect(); d = drone; });

describe("session over USB", () => {
  it("telemetry, a parameter and a calibration work, every command in a CMD frame", async () => {
    d = new Drone();
    await connect(d);
    await d.setParam("maxTilt", 20);
    await until(() => d.param("maxTilt") === 20);
    await d.calStart(CalType.GYRO);
    await until(() => d.getSnapshot().calib?.type === CalType.GYRO);
    expect(d.getSnapshot().transport).toBe("usb");
    expect(d.getSnapshot().crcErrors).toBe(0);
  });

  it("flight commands are refused at once and never written, the sticks neither", async () => {
    d = new Drone();
    await connect(d);
    const refused = { result: AckResult.REJECTED, reason: Reason.NOT_OVER_USB };
    for (const p of [d.arm(), d.takeoff(1), d.land(), d.hold(), d.disarm(), d.launch(), d.flip(0), d.find(60), d.motorTest(1), d.motorReverse(1), d.setMode(1)]) await expect(p).rejects.toMatchObject(refused);
    d.setRc({ throttle: 500, yaw: 0, pitch: 0, roll: 0, buttons: 0 });
    await wait(500);
    d.setRc(null);
    expect(ops.every((op) => linkCarries("usb", op))).toBe(true);
    expect(ops).toContain(OP.HEARTBEAT);
    expect(d.getSnapshot().flight!.arm).toBe(ArmState.DISARMED);
  });

  it("KILL says at once that it was not sent", async () => {
    d = new Drone();
    await connect(d);
    const ends: string[] = [];
    d.onKillEnd((how) => ends.push(how));
    d.kill();
    expect(ends).toEqual(["notSent"]);
    expect(d.getSnapshot().kill.phase).toBe("idle");
    await wait(200);
    expect(ops).not.toContain(OP.KILL);
  });

  it("cable pulled: the session ends at once, no reconnection", async () => {
    d = new Drone();
    await connect(d);
    port.unplug();
    await until(() => d.getSnapshot().link === "idle", 500);
    expect(d.getSnapshot().dropped?.kind).toBe("usb");
  });

  it("the logs come through the same port, and closing them leaves the session", async () => {
    await connect(drone);
    await logsSession.connectUsb({ silent: true });
    expect(logsSession.get().usb.open).toBe(true);
    expect(logsSession.get().usb.entries.length).toBeGreaterThan(0);
    await logsSession.disconnectUsb();
    expect(drone.getSnapshot().link).toBe("connected");
    await logsSession.connectUsb({ silent: true });
    port.unplug();
    await until(() => !logsSession.get().usb.open, 1000);
  });

  it("the drone itself refuses what the app does not send", async () => {
    const sim = new SimDrone("indoor");
    sim.usbCommand(new Uint8Array([OP.KILL, 7]));
    const [f] = new StreamParser().push(sim.drainUsb()[0]);
    expect([f.type, ...f.payload.slice(0, 4)]).toEqual([FT.ACK, OP.KILL, 7, AckResult.REJECTED, Reason.NOT_OVER_USB]);
  });
});

it("pages: no cockpit, no pre-flight and no motor test over the cable", () => {
  expect(["cockpit", "preflight", "telemetry", "settings", "logs"].map((p) => needsFlightLink(p))).toEqual([true, true, false, false, false]);
  expect([needsFlightLink("calib", String(CalType.MOTORS)), needsFlightLink("calib", String(CalType.COMPASS))]).toEqual([true, false]);
  expect(homePage({ link: "connected", transport: "usb" })).toBe("#/connect");
  expect(homePage({ link: "connected", transport: "ble" })).toBe("#/cockpit");
});
