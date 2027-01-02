/**
 * A program made of blocks, as Blockly saves it (JSON), read without Blockly: walk() gives one order at a time. The same
 * walk serves the check before the flight (analyse) and the flight (runner.ts): what was checked is what flies.
 * Pure module.
 */
import { seconds, SETTLE_S, V_DEFAULT, V_MIN, YAW_DPS } from "./motion";

export interface Block {
  type: string;
  id?: string;
  x?: number;
  y?: number;
  fields?: Record<string, unknown>;
  inputs?: Record<string, { block?: Block; shadow?: Block }>;
  next?: { block?: Block };
  extraState?: { elseIfCount?: number; hasElse?: boolean } | string;
}
export interface Program { blocks?: { blocks?: Block[] } }

export type Direction = "forward" | "back" | "left" | "right" | "up" | "down";
export const DIRECTIONS: readonly Direction[] = ["forward", "back", "left", "right", "up", "down"];

/** id: the block that asks for it */
export type Order = { id: string } & (
  | { op: "takeoff"; h: number }
  | { op: "land" }
  | { op: "move"; dir: Direction; m: number; v: number }
  | { op: "turn"; side: "left" | "right"; deg: number }
  | { op: "hover"; s: number });

/** what the blocks may ask the drone */
export interface Sensors { battery(): number; height(): number }

/** more blocks than this without an end: loops inside loops */
const STEPS_MAX = 20_000;
export const ORDERS_MAX = 400;
export class TooLong extends Error {}

export const field = (b: Block, name: string) => b.fields?.[name];
export const number = (b: Block, name: string) => { const v = Number(field(b, name)); return Number.isFinite(v) ? v : 0; };
export const input = (b: Block | undefined, name: string) => b?.inputs?.[name]?.block ?? b?.inputs?.[name]?.shadow;
const blocks = (p: Program) => p.blocks?.blocks ?? [];
/** the first block under "when the pilot starts" */
export const firstBlock = (p: Program) => blocks(p).find((b) => b.type === "aw_start")?.next?.block;
/** the conditions of an "if": [condition, blocks], and the "else" */
export function branches(b: Block) {
  const extra = typeof b.extraState === "object" ? b.extraState : undefined;
  const n = 1 + (extra?.elseIfCount ?? 0);
  return {
    when: Array.from({ length: n }, (_, i) => ({ cond: input(b, `IF${i}`), then: input(b, `DO${i}`) })),
    otherwise: input(b, "ELSE"), hasElse: b.type === "controls_ifelse" || !!extra?.hasElse,
  };
}

function value(b: Block | undefined, s: Sensors): number {
  switch (b?.type) {
    case "math_number": return number(b, "NUM");
    case "aw_battery": return s.battery();
    case "aw_height": return s.height();
    default: return 0;
  }
}
/** an empty condition is false */
function holds(b: Block | undefined, s: Sensors): boolean {
  if (b?.type !== "logic_compare") return false;
  const l = input(b, "A"), r = input(b, "B");
  if (!l || !r) return false;
  const x = value(l, s), y = value(r, s);
  switch (field(b, "OP")) {
    case "EQ": return x === y;
    case "NEQ": return x !== y;
    case "LT": return x < y;
    case "LTE": return x <= y;
    case "GT": return x > y;
    case "GTE": return x >= y;
    default: return false;
  }
}

/** The orders, one at a time: the sensors are read when the block is reached. Ends at the first landing. */
export function* walk(p: Program, s: Sensors): Generator<Order, void, void> {
  let v = V_DEFAULT, steps = 0;
  /** true: the program is over */
  function* run(first: Block | undefined): Generator<Order, boolean, void> {
    for (let b = first; b; b = b.next?.block) {
      if (++steps > STEPS_MAX) throw new TooLong();
      const id = b.id ?? "";
      switch (b.type) {
        case "aw_takeoff": yield { id, op: "takeoff", h: number(b, "H") }; break;
        case "aw_land": yield { id, op: "land" }; return true;
        case "aw_move": yield { id, op: "move", dir: (field(b, "DIR") as Direction) ?? "forward", m: number(b, "M"), v }; break;
        case "aw_turn": yield { id, op: "turn", side: field(b, "SIDE") === "right" ? "right" : "left", deg: number(b, "DEG") }; break;
        case "aw_hover": yield { id, op: "hover", s: number(b, "S") }; break;
        case "aw_speed": v = Math.max(V_MIN, number(b, "V")); break;
        case "controls_repeat":
          for (let i = 0; i < number(b, "TIMES"); i++) {
            if (++steps > STEPS_MAX) throw new TooLong();
            if (yield* run(input(b, "DO"))) return true;
          }
          break;
        case "controls_if": case "controls_ifelse": {
          const { when, otherwise } = branches(b);
          if (yield* run((when.find((w) => holds(w.cond, s)) ?? { then: otherwise }).then)) return true;
          break;
        }
      }
    }
    return false;
  }
  yield* run(firstBlock(p));
}

/* ---- the check before the flight ---- */

/** forward and right of the heading at the start, up from the floor, heading + to the right */
export interface Pose { fwd: number; right: number; h: number; deg: number }

/** the goal of an order, from the goal of the one before */
export function goal(o: Order, p: Pose): Pose {
  if (o.op === "takeoff") return { ...p, h: o.h };
  if (o.op === "land") return { ...p, h: 0 };
  if (o.op === "turn") return { ...p, deg: p.deg + (o.side === "right" ? o.deg : -o.deg) };
  if (o.op !== "move") return p;
  if (o.dir === "up" || o.dir === "down") return { ...p, h: p.h + (o.dir === "up" ? o.m : -o.m) };
  const a = ((p.deg + { forward: 0, right: 90, back: 180, left: -90 }[o.dir]) * Math.PI) / 180;
  return { ...p, fwd: p.fwd + o.m * Math.cos(a), right: p.right + o.m * Math.sin(a) };
}

/** s until the drone says that it is done */
export function duration(o: Order, from: Pose): number {
  switch (o.op) {
    case "takeoff": return o.h / 0.5 + 1;
    case "land": return from.h / 0.4 + 2;
    case "move": return seconds(o.m, o.v) + SETTLE_S;
    case "turn": return o.deg / YAW_DPS + SETTLE_S;
    case "hover": return o.s;
  }
}

/** lowest height of an order over the floor, and how far under the limit of the drone it must stay (fc_guided.c) */
export const LOW_M = 0.4;
export const UNDER_TOP_M = 0.2;
export const RADIUS_MAX = 10;

export type Problem = { key: "empty" | "noTakeoff" | "twice" | "tooLong" | "far" } | { key: "high" | "low"; order: Order; limit: number };
export interface Plan {
  orders: number;
  seconds: number;
  /** largest distance from the start, m */
  reach: number;
  path: Pose[];
  /** it cannot fly so */
  problem: Problem | null;
  /** no landing at the end: the drone goes on hovering */
  hangs: boolean;
}

/** The flight without the drone. An "if" goes the way it would go now. top: height limit of the drone, m. */
export function analyse(p: Program, s: { battery: number; top: number }): Plan {
  let pose: Pose = { fwd: 0, right: 0, h: 0, deg: 0 }, air = false;
  const plan: Plan = { orders: 0, seconds: 0, reach: 0, path: [pose], problem: null, hangs: false };
  const fail = (problem: Problem) => ({ ...plan, problem });
  if (!firstBlock(p)) return fail({ key: "empty" });
  const high = s.top - UNDER_TOP_M, E = 1e-6;
  try {
    for (const o of walk(p, { battery: () => s.battery, height: () => pose.h })) {
      if (++plan.orders > ORDERS_MAX) return fail({ key: "tooLong" });
      if (o.op === "takeoff") { if (air) return fail({ key: "twice" }); air = true; }
      else if (!air) return fail({ key: "noTakeoff" });
      plan.seconds += duration(o, pose);
      pose = goal(o, pose);
      plan.path.push(pose);
      if (o.op === "land") { air = false; continue; }
      if (pose.h > high + E) return fail({ key: "high", order: o, limit: high });
      if (pose.h < LOW_M - E) return fail({ key: "low", order: o, limit: LOW_M });
      plan.reach = Math.max(plan.reach, Math.hypot(pose.fwd, pose.right));
    }
  } catch (e) {
    if (e instanceof TooLong) return fail({ key: "tooLong" });
    throw e;
  }
  if (!plan.orders) return fail({ key: "empty" });
  if (plan.reach > RADIUS_MAX) return fail({ key: "far" });
  return { ...plan, hangs: air };
}

/** smallest circle for the pilot to allow, whole metres, with some room for the errors of the drone */
export const radiusFor = (reach: number) => Math.min(RADIUS_MAX, Math.max(1, Math.ceil(reach + 0.3)));
