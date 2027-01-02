/**
 * Programs made of blocks (ADR 0033): #/programs puts them together, #/programs/try flies them in the simulator,
 * #/programs/fly flies them with the drone. #/programs/pc is another page: the orders come from a PC (src/pc).
 */
import { useEffect, useMemo, useRef, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { ArmState } from "../protocol/ids";
import { go, useDrone, useSettings, useViewport } from "../ui/hooks";
import { Icon } from "../ui/icons";
import { toast } from "../ui/kit";
import { figures, orderText } from "./AirView";
import { BlocksEditor, type EditorHandle } from "./BlocksEditor";
import { EXAMPLES, EMPTY } from "./examples";
import { FlyPane } from "./FlyPane";
import { analyse, type Plan } from "./program";
import { ProgramsDialog } from "./ProgramsDialog";
import { toPython } from "./python";
import { programs } from "./store";
import { TryPane } from "./TryPane";

/** height limit of the drone that is connected; of an indoor one when there is none */
function useRoom() {
  const s = useDrone();
  const indoor = !s.caps || drone.indoorRules, max = drone.param("gfMaxAlt");
  return { indoor, top: indoor ? Math.min(max, drone.param("gfCeiling")) : max, battery: s.power?.pct ?? 100 };
}

/** the result of the check: what it will do, or what is wrong */
function Verdict({ plan }: { plan: Plan }) {
  const { t, lang } = useT();
  const n = figures(lang), p = plan.problem;
  if (p) return <p className="warn">{"order" in p ? t(`programs.problem.${p.key}`, { order: orderText(p.order, t, lang), m: n(p.limit) }) : t(`programs.problem.${p.key}`)}</p>;
  return (
    <>
      <p>{t("programs.plan", { n: plan.orders, s: Math.round(plan.seconds), m: n(plan.reach) })}</p>
      {plan.hangs && <p className="warn">{t("programs.hangs")}</p>}
    </>
  );
}

function Python({ text }: { text: string }) {
  const { t } = useT();
  const copy = async () => {
    try { await navigator.clipboard.writeText(text); toast(t("programs.copied")); } catch { toast(t("programs.notCopied"), "warn"); }
  };
  return (
    <section className="prog-side" aria-label="Python">
      <div className="prog-tag"><b>Python</b><span>{t("programs.pythonHint")}</span><button className="btn small" onClick={copy}>{t("programs.copy")}</button></div>
      <pre className="prog-code" tabIndex={0}>{text}</pre>
    </section>
  );
}

export function ProgramScreen({ view }: { view?: string }) {
  const { t, lang } = useT();
  const st = useSettings();
  const s = useDrone();
  const vp = useViewport();
  const room = useRoom();
  const editor = useRef<EditorHandle>(null);
  const [tab, setTab] = useState<"blocks" | "python">("blocks");
  const [list, setList] = useState(false);
  const [order, setOrder] = useState<string | null>(null);
  useSyncExternalStore(programs.subscribe, programs.get);
  const open = programs.opened;
  useEffect(() => { if (!open) programs.add(t("programs.example.square"), EXAMPLES.square); }, [!open]);   // eslint-disable-line react-hooks/exhaustive-deps

  const armed = s.flight?.arm === ArmState.ARMED;
  const mode = armed || view === "fly" ? "fly" : view === "try" ? "try" : "edit";        // motors on: nothing but the flight
  useEffect(() => { if (armed && view !== "fly") go("programs/fly"); }, [armed, view]);
  const program = open?.program ?? EMPTY;
  const plan = useMemo(() => analyse(program, { battery: room.battery, top: room.top }), [program, room.battery, room.top]);
  const text = useMemo(() => toPython(program), [program]);
  // a program that cannot fly has no flight page, unless the drone is already up: then the way down must stay
  const stuck = mode !== "edit" && !!plan.problem && !armed;
  useEffect(() => { if (stuck) go("programs"); }, [stuck]);
  const narrow = vp.w < 700, editing = mode === "edit" || stuck;
  const toBlocks = () => go("programs");
  const showBlocks = !narrow || (editing && tab === "blocks");

  return (
    <div className="page programs">
      <header className="topbar">
        {!armed && <a className="btn icon" href={editing ? "#/connect" : "#/programs"} aria-label={t("common.back")}><Icon name="back" /></a>}
        <h1 className={narrow && editing ? "sr-only" : undefined}>{t("programs.title")}</h1>
        {editing ? (
          <>
            <button className="btn prog-open" onClick={() => setList(true)} aria-haspopup="dialog"><span>{open?.name || t("programs.unnamed")}</span><Icon name="down" size={18} /></button>
            <button className="btn icon" aria-label={t("programs.undo")} title={t("programs.undo")} onClick={() => editor.current?.undo()}><Icon name="undo" /></button>
            <button className="btn icon" aria-label={t("programs.redo")} title={t("programs.redo")} onClick={() => editor.current?.redo()}><Icon name="redo" /></button>
            <a className={`btn${narrow ? " icon" : ""}`} href="#/programs/pc" aria-label={t("pc.title")} title={t("pc.title")}><Icon name="laptop" />{!narrow && t("pc.title")}</a>
          </>
        ) : <span className="prog-title">{open?.name}</span>}
      </header>
      {narrow && editing && (
        <div className="prog-tabs" role="group" aria-label={t("programs.title")}>
          <button aria-pressed={tab === "blocks"} onClick={() => setTab("blocks")}>{t("programs.blocks")}</button>
          <button aria-pressed={tab === "python"} onClick={() => setTab("python")}>Python</button>
        </div>
      )}
      <main className="prog-main">
        <div className="prog-left" hidden={!showBlocks}>
          {open && <BlocksEditor key={`${open.id}-${lang}-${narrow}`} ref={editor} program={program} theme={st.theme} narrow={narrow} running={order} locked={!editing}
            onChange={(p) => programs.change(open.id, { program: p })} />}
        </div>
        {editing ? (!narrow || tab === "python") && <Python text={text} />
          : mode === "try" ? <TryPane program={program} plan={plan} top={room.top} indoor={room.indoor} onOrder={setOrder} onClose={toBlocks} />
          : <FlyPane program={program} plan={plan} onOrder={setOrder} onClose={toBlocks} />}
      </main>
      {editing && (
        <footer className="prog-foot">
          <div className="prog-verdict" role="status"><Verdict plan={plan} /></div>
          <button className="btn" disabled={!!plan.problem} onClick={() => go("programs/try")}><Icon name="sim" size={18} />{t("programs.try")}</button>
          <button className="btn primary" disabled={!!plan.problem} onClick={() => go("programs/fly")}>{t("programs.fly")}</button>
        </footer>
      )}
      {list && <ProgramsDialog onClose={() => setList(false)} />}
    </div>
  );
}
