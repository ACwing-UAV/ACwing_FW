/** The programs that the app brings along. */
import type { Block, Direction, Program } from "./program";

const b = (type: string, fields: Block["fields"] = {}, more: Partial<Block> = {}): Block => ({ type, fields, ...more });
/** one under the other */
const chain = (...l: Block[]): Block => l.reduceRight((next, x) => ({ ...x, next: { block: next } }));
const move = (DIR: Direction, M: number) => b("aw_move", { DIR, M });
const repeat = (TIMES: number, body: Block) => b("controls_repeat", { TIMES }, { inputs: { DO: { block: body } } });
export const compare = (OP: string, NUM: number): Block =>
  b("logic_compare", { OP }, { inputs: { A: { block: b("aw_battery") }, B: { block: b("math_number", { NUM }) } } });
export const startWith = (...l: Block[]): Program => ({ blocks: { blocks: [{ ...chain(b("aw_start"), ...l), x: 24, y: 24 }] } });

export const EXAMPLES = {
  square: startWith(b("aw_takeoff", { H: 1 }), repeat(4, chain(move("forward", 1), b("aw_turn", { SIDE: "right", DEG: 90 }))), b("aw_land")),
  stairs: startWith(b("aw_takeoff", { H: 0.6 }), repeat(3, chain(move("up", 0.3), move("forward", 0.5))), b("aw_turn", { SIDE: "left", DEG: 360 }), b("aw_land")),
  charged: startWith(b("aw_takeoff", { H: 1 }), b("controls_ifelse", {}, {
    inputs: { IF0: { block: compare("GT", 50) }, DO0: { block: chain(b("aw_speed", { V: 1 }), move("forward", 2), move("back", 2)) }, ELSE: { block: b("aw_hover", { S: 3 }) } },
  }), b("aw_land")),
} satisfies Record<string, Program>;
export type ExampleName = keyof typeof EXAMPLES;
/** a new program flies already: up, and down again */
export const EMPTY: Program = startWith(b("aw_takeoff", { H: 1 }), b("aw_land"));
