/** The area where the blocks are put together. Blockly owns everything inside its box; this component starts it, gives it a
 *  program and hears of the changes. Mounted again (key) for another program, language or layout. */
import { useEffect, useImperativeHandle, useRef, useState, type Ref } from "react";
import type { WorkspaceSvg } from "blockly/core";
import { useT } from "../i18n";
import { blocklyTheme, defineBlocks, loadBlockly, readProgram, toolbox } from "./blocks";
import type { Program } from "./program";

export interface EditorHandle { undo(): void; redo(): void }

export function BlocksEditor({ ref, program, onChange, theme, narrow, running, locked }: {
  ref?: Ref<EditorHandle>; program: Program; onChange: (p: Program) => void; theme: string; narrow: boolean; running: string | null; locked: boolean;
}) {
  const { t, lang } = useT();
  const box = useRef<HTMLDivElement>(null);
  const live = useRef<{ B: Awaited<ReturnType<typeof loadBlockly>>; ws: WorkspaceSvg } | null>(null);
  const [state, setState] = useState<"loading" | "ready" | "failed">("loading");
  const changed = useRef(onChange);
  changed.current = onChange;
  const first = useRef(program);

  useEffect(() => {
    let gone = false, seen: ResizeObserver | null = null;
    void (async () => {
      const B = await loadBlockly(lang);
      if (gone || !box.current) return;
      defineBlocks(B, t);
      const ws = B.inject(box.current, {
        renderer: "zelos", theme: blocklyTheme(B, theme), media: "./blockly/", sounds: false, modalInputs: false, toolbox: toolbox(t),
        horizontalLayout: narrow, toolboxPosition: narrow ? "end" : "start", trashcan: !narrow,
        zoom: { startScale: narrow ? 0.82 : 0.9, pinch: true, wheel: true, controls: !narrow }, move: { scrollbars: true, drag: true, wheel: false },
      });
      live.current = { B, ws };
      B.Events.disable();
      try {
        B.serialization.workspaces.load(first.current as Record<string, unknown>, ws);
        changed.current(readProgram(B, ws));           // an example has no block ids yet: the flight shows its block by them
      } catch (e) {
        console.warn("program:", e);                 // saved by another version: what could be read is shown
      } finally {
        B.Events.enable();
      }
      ws.clearUndo();
      // blocks that hang from nothing are not flown: they are drawn so
      ws.addChangeListener(B.Events.disableOrphans);
      ws.addChangeListener((e) => { if (!e.isUiEvent && !ws.isDragging()) changed.current(readProgram(B, ws)); });
      seen = new ResizeObserver(() => B.svgResize(ws));
      seen.observe(box.current);
      setState("ready");
    })().catch((e: unknown) => { console.warn("blocks:", e); if (!gone) setState("failed"); });
    return () => {
      gone = true;
      seen?.disconnect();
      live.current?.ws.dispose();
      live.current = null;
    };
  }, []);   // eslint-disable-line react-hooks/exhaustive-deps

  useEffect(() => { const l = live.current; if (l) l.ws.setTheme(blocklyTheme(l.B, theme)); }, [theme]);
  useEffect(() => { if (locked) live.current?.B.hideChaff(); }, [locked]);
  useEffect(() => {
    const svg = running ? live.current?.ws.getBlockById(running)?.getSvgRoot() : null;
    svg?.classList.add("prog-now");
    return () => svg?.classList.remove("prog-now");
  }, [running, state]);
  useImperativeHandle(ref, () => ({ undo: () => live.current?.ws.undo(false), redo: () => live.current?.ws.undo(true) }), []);

  return (
    <div className={`prog-blocks${locked ? " locked" : ""}`}>
      {/* what is being typed or held here must not fly the drone, and the drone must not hear it */}
      <div ref={box} className="prog-ws" inert={locked} />
      {state !== "ready" && <p className="prog-wait">{t(state === "failed" ? "programs.noEditor" : "common.loading")}</p>}
    </div>
  );
}
