/** The same program in Python, for who wants to go on with text. Shown and copied, never read back. Pure module. */
import { branches, field, firstBlock, input, number, type Block, type Program } from "./program";

const OPS: Record<string, string> = { EQ: "==", NEQ: "!=", LT: "<", LTE: "<=", GT: ">", GTE: ">=" };

function expression(b: Block | undefined): string {
  switch (b?.type) {
    case "math_number": return String(number(b, "NUM"));
    case "aw_battery": return "drone.battery";
    case "aw_height": return "drone.height";
    case "logic_compare": {
      const l = input(b, "A"), r = input(b, "B");
      return l && r ? `${expression(l)} ${OPS[String(field(b, "OP"))] ?? "=="} ${expression(r)}` : "False";
    }
    default: return "False";
  }
}

function lines(first: Block | undefined, pad: string): string[] {
  const out: string[] = [], put = (s: string) => out.push(pad + s);
  const body = (b: Block | undefined) => { const l = lines(b, `${pad}    `); out.push(...(l.length ? l : [`${pad}    pass`])); };
  for (let b = first; b; b = b.next?.block) {
    switch (b.type) {
      case "aw_takeoff": put(`drone.takeoff(${number(b, "H")})`); break;
      case "aw_land": put("drone.land()"); break;
      case "aw_move": put(`drone.${field(b, "DIR")}(${number(b, "M")})`); break;
      case "aw_turn": put(`drone.turn_${field(b, "SIDE")}(${number(b, "DEG")})`); break;
      case "aw_hover": put(`drone.hover(${number(b, "S")})`); break;
      case "aw_speed": put(`drone.speed = ${number(b, "V")}`); break;
      case "controls_repeat": put(`for _ in range(${number(b, "TIMES")}):`); body(input(b, "DO")); break;
      case "controls_if": case "controls_ifelse": {
        const { when, otherwise, hasElse } = branches(b);
        when.forEach((w, i) => { put(`${i ? "elif" : "if"} ${expression(w.cond)}:`); body(w.then); });
        if (hasElse) { put("else:"); body(otherwise); }
        break;
      }
    }
  }
  return out;
}

export const toPython = (p: Program) =>
  ["from acwing import Drone", "", "drone = Drone()", "drone.wait_for_pilot()", ...lines(firstBlock(p), "")].join("\n") + "\n";
