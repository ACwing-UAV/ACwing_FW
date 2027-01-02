import { describe, expect, it } from "vitest";
import { compare, EMPTY, EXAMPLES, startWith } from "./examples";
import { along, seconds } from "./motion";
import { analyse, radiusFor, TooLong, walk, type Block, type Program } from "./program";
import { toPython } from "./python";
import { toMove } from "./runner";
import { Track } from "./track";

const room = { battery: 80, top: 2 };
const ops = (p: Program, battery = 80) => [...walk(p, { battery: () => battery, height: () => 1 })].map((o) => o.op);
const b = (type: string, fields: Block["fields"] = {}, more: Partial<Block> = {}): Block => ({ type, fields, ...more });
const up = b("aw_takeoff", { H: 1 }), land = b("aw_land");
const move = (DIR: string, M: number) => b("aw_move", { DIR, M });

describe("program", () => {
  it("walks the examples, and they can all fly in a room", () => {
    expect(ops(EXAMPLES.square)).toEqual(["takeoff", ...Array(4).fill(["move", "turn"]).flat(), "land"]);
    for (const p of [...Object.values(EXAMPLES), EMPTY]) expect(analyse(p, room)).toMatchObject({ problem: null, hangs: false });
  });
  it("the square comes back to the start", () => {
    const a = analyse(EXAMPLES.square, room), end = a.path[a.path.length - 1];
    expect(Math.hypot(end.fwd, end.right)).toBeLessThan(1e-9);
    expect(a.reach).toBeCloseTo(Math.SQRT2);
    expect(radiusFor(a.reach)).toBe(2);
    expect(a.orders).toBe(10);
  });
  it("an if goes the way of the battery", () => {
    expect(ops(EXAMPLES.charged, 80)).toEqual(["takeoff", "move", "move", "land"]);
    expect(ops(EXAMPLES.charged, 40)).toEqual(["takeoff", "hover", "land"]);
  });
  it("else if, and a condition left empty", () => {
    const p = (battery: number) => ops(startWith(up, b("controls_if", {}, {
      extraState: { elseIfCount: 1, hasElse: false },
      inputs: { DO0: { block: move("up", 0.1) }, IF1: { block: compare("LTE", 30) }, DO1: { block: land } },
    }), move("forward", 1), land), battery);
    expect(p(30)).toEqual(["takeoff", "land"]);                 // a landing inside an if ends the program
    expect(p(31)).toEqual(["takeoff", "move", "land"]);
  });
  it("right is right also after a turn", () => {
    const a = analyse(startWith(up, b("aw_turn", { SIDE: "left", DEG: 90 }), move("right", 2), land), room), e = a.path[a.path.length - 1];
    expect(e.fwd).toBeCloseTo(2);
    expect(e.right).toBeCloseTo(0);
  });
  it("says what is wrong", () => {
    const key = (...l: Block[]) => analyse(startWith(...l), room).problem?.key;
    expect(analyse({}, room).problem?.key).toBe("empty");
    expect(key(move("forward", 1), land)).toBe("noTakeoff");
    expect(key(up, up, land)).toBe("twice");
    expect(key(up, move("up", 0.9), land)).toBe("high");
    expect(key(up, move("up", 0.8), land)).toBeUndefined();
    expect(key(up, move("down", 0.7), land)).toBe("low");
    expect(key(up, move("forward", 10), move("forward", 1), land)).toBe("far");
    expect(analyse(startWith(up), room)).toMatchObject({ problem: null, hangs: true });
  });
  it("loops without an end are cut, also empty ones", () => {
    const loop = (body?: Block) => b("controls_repeat", { TIMES: 1e9 }, body ? { inputs: { DO: { block: body } } } : {});
    expect(analyse(startWith(up, loop(b("aw_hover", { S: 1 })), land), room).problem?.key).toBe("tooLong");
    expect(analyse(startWith(up, loop(), land), room).problem?.key).toBe("tooLong");
    expect(() => ops(startWith(up, loop(loop())))).toThrow(TooLong);
  });
});

describe("motion", () => {
  it("speeds up, brakes and arrives", () => {
    for (const [d, v] of [[1, 0.5], [0.2, 1], [5, 1.5]]) {
      const T = seconds(d, v);
      expect(along(T, d, v).s).toBe(d);
      expect(along(T / 2, d, v).s).toBeCloseTo(d / 2);
      expect(along(T - 1e-4, d, v).s).toBeCloseTo(d, 3);
      expect(along(T / 2, d, v).v).toBeLessThanOrEqual(v);
    }
  });
});

it("Python", () => {
  expect(toPython(EXAMPLES.charged)).toBe(`from acwing import Drone

drone = Drone()
drone.wait_for_pilot()
drone.takeoff(1)
if drone.battery > 50:
    drone.speed = 1
    drone.forward(2)
    drone.back(2)
else:
    drone.hover(3)
drone.land()
`);
  expect(toPython(startWith(b("controls_repeat", { TIMES: 2 })))).toContain("for _ in range(2):\n    pass\n");
});

it("an order on the link: left and turns to the left are positive", () => {
  expect(toMove({ id: "", op: "move", dir: "right", m: 2, v: 1 }, 1)).toMatchObject({ fwd: 0, left: -2, v: 1 });
  expect(toMove({ id: "", op: "turn", side: "right", deg: 90 }, 1)).toMatchObject({ turn: -90 });
  expect(toMove({ id: "", op: "takeoff", h: 1 }, 1.05)).toBeNull();
  expect(toMove({ id: "", op: "takeoff", h: 1.5 }, 1)).toMatchObject({ up: 0.5 });
});

it("the track turns north and east into forward and right, and does not fill a gap", () => {
  const t = new Track(90);                 // the drone looks east
  for (let i = 0; i <= 10; i++) t.nav([0, 1, 0], i * 200);
  expect(t.now.fwd).toBeCloseTo(2);
  expect(t.now.right).toBeCloseTo(0);
  t.nav([0, 1, 0], 9000);
  expect(t.now.fwd).toBeCloseTo(2);
  t.nav([-1, 0, 0], 9200);
  expect(t.now.right).toBeGreaterThan(0);
});
