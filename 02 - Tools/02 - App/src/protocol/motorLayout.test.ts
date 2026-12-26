import { readFileSync } from "node:fs";
import { describe, expect, it } from "vitest";
import { LAYOUTS, mapOk } from "./motorLayout";
import { Cmd } from "./commands";
import { AckResult, PARAM_BY_KEY, Reason } from "./ids";
import { SimDrone } from "../sim/simDrone";

/** the table of the firmware: roll, pitch and yaw factors of every layout */
const C = readFileSync(new URL("../../../../00 - FC_FW/App/control/motor_layout.c", import.meta.url), "utf8");
const def: Record<string, number> = Object.fromEntries([...C.matchAll(/#define (A\d+)\s+([\d.]+)f/g)].map((m) => [m[1], +m[2]]));
const nums = (s: string) => s.split(",").map((v) => { const x = v.trim().replace(/f$/, ""); return /A\d/.test(x) ? def[x.replace(/[+-]/, "")] * (x.startsWith("-") ? -1 : 1) : +x; });
const table = [...C.matchAll(/\{ ML_(\w+), (\d)u,\s*\{([^}]*)\},\s*\{([^}]*)\},\s*\{([^}]*)\}/g)].map((m) => ({ n: +m[2], r: nums(m[3]), p: nums(m[4]), y: nums(m[5]) }));

describe("motor layouts, as motor_layout.c", () => {
  it("same motors, same direction, drawn where they are", () => {
    expect(table.length).toBe(5);
    table.forEach((f, id) => {
      const L = LAYOUTS[id];
      expect(L.length).toBe(f.n);
      L.forEach((m, i) => {
        expect(m.cw, `layout ${id} M${i + 1}`).toBe(f.y[i] > 0);
        if (m.pos === "rear") return expect(f.r[i]).toBe(0);            // drawn side by side
        expect(Math.sign(+(0.5 - m.x).toFixed(3)), `layout ${id} M${i + 1} side`).toBe(Math.sign(f.r[i]) + 0);
        expect(Math.sign(+(m.y - 0.5).toFixed(3)), `layout ${id} M${i + 1} front`).toBe(Math.sign(f.p[i]) + 0);
      });
    });
  });
  it("output map: all default, or one of its own each", () => {
    expect([mapOk(8, [0, 0, 0, 0, 0, 0, 0, 0]), mapOk(6, [6, 5, 4, 3, 2, 1, 1]), mapOk(6, [1, 2, 3, 4, 5, 5]), mapOk(4, [1, 2, 3, 0]), mapOk(6, [0, 0, 0, 0, 0, 0], 4)]).toEqual([true, true, false, false, false]);
  });
  it("simulator: a new layout waits for the restart, then the drone has its motors", () => {
    const d = new SimDrone("indoor");
    const p = d as unknown as { nMotors: number; layoutState(): number; checks(): { ready: boolean }; exec(op: number, r: unknown): [number, number] };
    const seen: number[][] = [];
    d.onSubscribe();
    d.command(Cmd.paramSet(1, PARAM_BY_KEY.motorLayout.id, 4));
    seen.push([p.nMotors, p.layoutState()]);
    expect(p.checks().ready).toBe(false);
    d.onSubscribe();
    seen.push([p.nMotors, p.layoutState()]);
    d.command(Cmd.paramSet(2, PARAM_BY_KEY.motorOut1.id, 3)); d.onSubscribe();
    seen.push([p.nMotors, p.layoutState()]);
    expect(seen).toEqual([[4, -2], [8, 0], [8, -1]]);
    expect([AckResult.REJECTED, Reason.MOTOR_LAYOUT]).toEqual([1, 27]);
  });
});
