/** The programs of this device: open, rename, delete, begin a new one, take an example. */
import { useEffect, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { Icon } from "../ui/icons";
import { Confirm } from "../ui/kit";
import { EMPTY, EXAMPLES, type ExampleName } from "./examples";
import { NAME_MAX, programs } from "./store";

export function ProgramsDialog({ onClose }: { onClose: () => void }) {
  const { t } = useT();
  const shelf = useSyncExternalStore(programs.subscribe, programs.get);
  const open = programs.opened;
  const [erase, setErase] = useState(false);
  useEffect(() => {
    const key = (e: KeyboardEvent) => { if (e.key === "Escape") onClose(); };
    addEventListener("keydown", key);
    return () => removeEventListener("keydown", key);
  }, [onClose]);
  const then = (fn: () => void) => () => { fn(); onClose(); };
  if (erase && open) {
    return <Confirm danger title={t("programs.deleteAsk", { name: open.name })} yes={t("programs.delete")} onNo={() => setErase(false)} onYes={() => { programs.remove(open.id); setErase(false); }} />;
  }
  return (
    <div className="modal-back" role="dialog" aria-modal="true" aria-label={t("programs.mine")} onClick={onClose}>
      <div className="modal prog-list" onClick={(e) => e.stopPropagation()}>
        <div className="head"><h2 className="card-title">{t("programs.mine")}</h2><button className="btn icon" aria-label={t("common.close")} onClick={onClose} autoFocus><Icon name="close" /></button></div>
        {!programs.kept && <p className="banner warn">{t("programs.notKept")}</p>}
        {open && (
          <label className="prog-name">{t("programs.name")}
            <span><input className="input" value={open.name} maxLength={NAME_MAX} onChange={(e) => programs.change(open.id, { name: e.target.value })} />
              <button className="btn icon" aria-label={t("programs.delete")} title={t("programs.delete")} onClick={() => setErase(true)}><Icon name="trash" /></button></span>
          </label>
        )}
        {shelf.list.filter((x) => x.id !== open?.id).map((x) => <button key={x.id} className="btn" onClick={then(() => programs.open(x.id))}>{x.name || t("programs.unnamed")}</button>)}
        <button className="btn primary" onClick={then(() => programs.add(t("programs.newName"), EMPTY))}>{t("programs.new")}</button>
        <span className="section-label">{t("programs.examples")}</span>
        {(Object.keys(EXAMPLES) as ExampleName[]).map((k) => <button key={k} className="btn" onClick={then(() => programs.add(t(`programs.example.${k}`), EXAMPLES[k]))}>{t(`programs.example.${k}`)}</button>)}
      </div>
    </div>
  );
}
