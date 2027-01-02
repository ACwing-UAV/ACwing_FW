/** The whole way: a program in Python, acwing-tools phone, a real network connection, the app, the simulated drone. Real
 *  time. Without the Python tools it is skipped; in the CI they are there. */
import { execFileSync, spawn, type ChildProcess } from "node:child_process";
import { connect, createServer, type AddressInfo } from "node:net";
import { afterAll, beforeAll, expect, it } from "vitest";
import { Drone } from "../link/drone";
import { neutral } from "../link/rcGate";
import { AutoAction, FF } from "../protocol/ids";
import { SimTransport } from "../sim/simTransport";
import { fromQr } from "./channel";
import { PcFlight } from "./pcFlight";
import { PcLink } from "./pcLink";
import type { OpenSocket } from "./socket";

const TOOLS = "../01 - Python", PYTHON = process.env.ACWING_PYTHON ?? "python3";
const env = { ...process.env, PYTHONUNBUFFERED: "1" };
const able = () => { try { execFileSync(PYTHON, ["-c", "import numpy, scipy, serial"], { stdio: "ignore" }); return true; } catch { return false; } };

const open: OpenSocket = (host, port, on) => new Promise((resolve, reject) => {
  const s = connect(port, host, () => resolve({ write: (b) => void s.write(b), close: () => s.destroy() }));
  s.on("data", (b: Buffer) => on.data(new Uint8Array(b)));
  s.on("error", reject);
  s.on("close", on.closed);
});
const freePort = () => new Promise<number>((r) => { const s = createServer().listen(0, "127.0.0.1", () => { const { port } = s.address() as AddressInfo; s.close(() => r(port)); }); });
const until = async (what: string, ok: () => boolean, ms = 20_000) => {
  for (const end = Date.now() + ms; !ok(); await new Promise((r) => setTimeout(r, 50))) if (Date.now() > end) throw new Error(`never: ${what}`);
};

const PROGRAM = `
from acwing import Drone, Refused
with Drone() as drone:
    drone.wait_for_pilot(30)
    print("go")
    drone.forward(0.5)
    try:
        drone.forward(5)
    except Refused:
        print("refused")
    drone.velocity(left=0.3)
    drone.hover(0.3)
    print("height", round(drone.height))
    drone.land()
    print("down")
`;
let helper: ChildProcess | undefined, program: ChildProcess | undefined;
const run = able() || process.env.CI ? it : it.skip;
let d: Drone;
beforeAll(async () => { d = new Drone(null); await d.connect(new SimTransport("indoor")); d.setRc(neutral(0)); });
afterAll(async () => { program?.kill(); helper?.kill(); await d.disconnect(); });

run("a program in Python flies the drone through the app", async () => {
  const phones = await freePort(), programs = await freePort();
  let said = "", out = "";
  helper = spawn(PYTHON, ["-m", "acwing_tools", "phone", "--address", "127.0.0.1", "--port", String(phones), "--programs", String(programs)], { cwd: TOOLS, env, stdio: ["ignore", "pipe", "inherit"] });
  helper.stdout!.on("data", (b: Buffer) => { said += b; });
  await until("the code", () => /code {5}(.+)/.test(said));
  const code = /code {5}(.+)/.exec(said)![1].replace(/ /g, "");

  await until("the drone", () => !!d.getSnapshot().caps && !!d.getSnapshot().flight);
  await new Promise((r) => setTimeout(r, 2500));
  await d.arm();
  await d.takeoff(1);
  const pc = new PcLink(d, open), f = () => d.getSnapshot().flight!;
  await pc.connect(fromQr(`ACWING:127.0.0.1:${phones}:${code}`)!);
  await until("the name", () => pc.getSnapshot().phase === "on");
  await until("up", () => !!(f().flags & FF.IN_AIR) && f().auto === AutoAction.NONE);

  program = spawn(PYTHON, ["-c", PROGRAM], { cwd: TOOLS, env: { ...env, ACWING_PORT: `tcp:127.0.0.1:${programs}` }, stdio: ["ignore", "pipe", "inherit"] });
  program.stdout!.on("data", (b: Buffer) => { out += b; });
  await until("the program", () => pc.getSnapshot().programs === 1);
  await new Promise((r) => setTimeout(r, 700));
  expect(out).not.toContain("go");                                 // no permission yet
  const flight = new PcFlight(d, pc, 2);
  await flight.start();
  await until("the end", () => flight.getSnapshot().phase === "ended", 40_000);
  await until("the last word", () => out.includes("down"));
  expect(out.trim().split(/\r?\n/).slice(-4)).toEqual(["go", "refused", "height 1", "down"]);
  expect(flight.getSnapshot()).toMatchObject({ end: "done", log: [{ state: "done" }, { state: "refused" }, { order: { speed: true } }, { order: "land" }] });
  expect(pc.getSnapshot().ms).toBeLessThan(500);
  pc.disconnect();
}, 90_000);
