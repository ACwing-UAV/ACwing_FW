/**
 * The blocks of the page, in the language of the app. The only file that loads Blockly, and only when the page opens: it
 * is as large as the rest of the app. What the blocks mean is in program.ts, which does not need Blockly.
 */
import type { Lang } from "../i18n";
import { compare } from "./examples";
import { DIRECTIONS, type Block, type Program } from "./program";

type T = (key: string) => string;
type Core = typeof import("blockly/core");

const FLIGHT = "#b94a20", MOVES = "#3460ad", SENSORS = "#25774d", LOGIC = "#5d6780", NUMBERS = "#4f586e";

const LOCALES: Record<Lang, () => Promise<unknown>> = {
  en: () => import("blockly/msg/en"), it: () => import("blockly/msg/it"), fr: () => import("blockly/msg/fr"),
  de: () => import("blockly/msg/de"), es: () => import("blockly/msg/es"),
};

export async function loadBlockly(lang: Lang): Promise<Core> {
  const [core, words] = await Promise.all([import("blockly/core"), LOCALES[lang](), import("blockly/blocks")]);
  const B = ("default" in core ? core.default : core) as Core;
  const w = words as { default?: Record<string, string> } & Record<string, string>;
  B.setLocale((w.default ?? w) as Record<string, string>);
  return B;
}

const num = (name: string, value: number, min: number, max: number, precision: number) => ({ type: "field_number", name, value, min, max, precision });

/** the words are read when a block is made: defined again when the language changes */
export function defineBlocks(B: Core, t: T) {
  const between = { previousStatement: null, nextStatement: null };
  const pick = (name: string, of: readonly string[], key: string) => ({ type: "field_dropdown", name, options: of.map((v) => [t(`programs.${key}.${v}`), v]) });
  const say = (k: string) => t(`programs.block.${k}`);
  const defs = [
    { type: "aw_start", message0: say("start"), nextStatement: null, colour: FLIGHT },
    { type: "aw_takeoff", message0: say("takeoff"), args0: [num("H", 1, 0.4, 3, 0.1)], ...between, colour: FLIGHT },
    { type: "aw_land", message0: say("land"), previousStatement: null, colour: FLIGHT },
    { type: "aw_move", message0: say("move"), args0: [pick("DIR", DIRECTIONS, "dir"), num("M", 1, 0.1, 10, 0.1)], ...between, colour: MOVES },
    { type: "aw_turn", message0: say("turn"), args0: [pick("SIDE", ["right", "left"], "side"), num("DEG", 90, 1, 360, 1)], ...between, colour: MOVES },
    { type: "aw_hover", message0: say("hover"), args0: [num("S", 2, 0, 60, 0.5)], ...between, colour: MOVES },
    { type: "aw_speed", message0: say("speed"), args0: [num("V", 0.5, 0.1, 1.5, 0.1)], ...between, colour: MOVES },
    { type: "aw_battery", message0: say("battery"), output: "Number", colour: SENSORS },
    { type: "aw_height", message0: say("height"), output: "Number", colour: SENSORS },
  ];
  for (const d of defs) {
    B.Blocks[d.type] = {
      init(this: import("blockly/core").Block) {
        this.jsonInit(d);
        if (d.type === "aw_start") this.setDeletable(false);      // a program has one, always
      },
    };
  }
}

export function toolbox(t: T) {
  const condition = { inputs: { IF0: { block: compare("GT", 50) } } };
  const category = (key: string, colour: string, l: (string | Block)[]) => ({
    kind: "category", name: t(`programs.category.${key}`), colour, contents: l.map((b) => ({ kind: "block", ...(typeof b === "string" ? { type: b } : b) })),
  });
  return {
    kind: "categoryToolbox",
    contents: [
      category("flight", FLIGHT, ["aw_takeoff", "aw_land"]),
      category("moves", MOVES, ["aw_move", "aw_turn", "aw_hover", "aw_speed"]),
      category("sensors", SENSORS, ["aw_battery", "aw_height"]),
      category("logic", LOGIC, [{ type: "controls_repeat", fields: { TIMES: 4 } }, { type: "controls_if", ...condition }, { type: "controls_ifelse", ...condition }, compare("GT", 50), "math_number"]),
    ],
  };
}

/** the colours of the page, read from the style sheet: one place for both themes */
export function blocklyTheme(B: Core, name: string) {
  const css = getComputedStyle(document.documentElement), c = (v: string) => css.getPropertyValue(v).trim() || "#888888";
  return B.Theme.defineTheme(`acwing-${name}`, {
    name: `acwing-${name}`, base: B.Themes.Classic,
    blockStyles: { logic_blocks: { colourPrimary: LOGIC }, loop_blocks: { colourPrimary: LOGIC }, math_blocks: { colourPrimary: NUMBERS } },
    fontStyle: { family: "Archivo, system-ui, sans-serif", size: 12 },
    componentStyles: {
      workspaceBackgroundColour: c("--bg"), toolboxBackgroundColour: c("--surface"), toolboxForegroundColour: c("--text"),
      flyoutBackgroundColour: c("--surface-2"), flyoutForegroundColour: c("--text"), flyoutOpacity: 1, scrollbarColour: c("--line-3"),
    },
  });
}

export const readProgram = (B: Core, ws: import("blockly/core").WorkspaceSvg) => B.serialization.workspaces.save(ws) as Program;
