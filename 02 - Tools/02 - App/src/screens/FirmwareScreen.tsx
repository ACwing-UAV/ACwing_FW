/**
 * Firmware update (#/firmware, ADR 0024): take a release or choose a signed file, send it over Bluetooth or USB, follow it until the new
 * firmware has confirmed itself. The work is in fwupdate/session.ts and goes on when this screen is closed.
 */
import { onTheGround } from "../link/groundLink";
import { useRef, useState, useSyncExternalStore } from "react";
import { useT } from "../i18n";
import { logsSession } from "../log/session";
import { ArmState } from "../protocol/ids";
import { fwAtLeast } from "../link/fwVersion";
import { usbAvailable } from "../link/serialTransport";
import type { LinkError } from "../link/transport";
import { fwSession, running, type FwState } from "../fwupdate/session";
import type { FwError } from "../fwupdate/client";
import { newRelease, releases, releasesFor, type Release } from "../fwupdate/releases";
import { useDrone, useViewport } from "../ui/hooks";
import { Icon, Mark } from "../ui/icons";
import { Confirm, Dot, toast } from "../ui/kit";

/** the first firmware that can receive another one */
const SINCE = [0, 46, 0];
const LOW_BATTERY = 50;
const STEPS = ["erase", "send", "check", "restart", "confirm"] as const;

function useErrorText() {
  const { t } = useT();
  return (e: FwError) => {
    const why = e.reason ? t(`reasons.${e.reason}`) : "";
    return e.kind === "refused" && why ? t("fw.err.refusedWhy", { why }) : t(`fw.err.${e.kind}`);
  };
}

function Progress({ run }: { run: FwState }) {
  const { t } = useT();
  const at = STEPS.indexOf(run.step as (typeof STEPS)[number]);
  const waiting = "waiting" in run && run.waiting;
  const pct = "part" in run && run.step !== "check" ? Math.round(run.part * 100) : null;
  const left = "leftS" in run ? run.leftS : null;
  const canStop = at < STEPS.indexOf("restart");
  return (
    <section className="card accent" role="status" aria-live="polite">
      <h2>{t("fw.running")}</h2>
      <ol style={{ margin: 0, padding: 0, listStyle: "none", display: "flex", flexDirection: "column", gap: 10 }}>
        {STEPS.map((x, i) => (
          <li key={x} aria-current={i === at ? "step" : undefined} style={{ display: "flex", alignItems: "center", gap: 10, color: i > at ? "var(--muted)" : undefined }}>
            <Dot state={i < at ? "ok" : i === at ? "warn" : "na"} />
            <span style={{ flex: 1, fontWeight: i === at ? 600 : 400 }}>{t(`fw.step.${x}`)}</span>
            {i === at && pct !== null && <span className="small muted">{pct} %{left !== null ? ` · ${t("logs.left", { t: `${Math.ceil(left)} s` })}` : ""}</span>}
          </li>
        ))}
      </ol>
      {pct !== null && <div className="progress" role="progressbar" aria-label={t("fw.running")} aria-valuenow={pct} aria-valuemin={0} aria-valuemax={100}><span style={{ width: `${pct}%` }} /></div>}
      {waiting && <div className="banner warn">{t("fw.waiting")}</div>}
      {!canStop && <div className="banner warn">{t("fw.keepPower")}</div>}
      {canStop && <div className="btn-row"><button className="btn" onClick={fwSession.cancel}>{t("common.cancel")}</button></div>}
    </section>
  );
}

/** The published releases: the newest one, the others folded */
function Releases({ chosen }: { chosen: boolean }) {
  const { t } = useT();
  const s = useDrone();
  const r = useSyncExternalStore(releases.subscribe, releases.get);
  const list = releasesFor(s, r);
  const fresh = newRelease(s, r);
  const take = async (rel: Release) => {
    const bytes = await releases.download(rel);
    if (bytes) fwSession.load(rel.file, bytes);
  };
  const row = (rel: Release, primary: boolean) => (
    <div key={rel.version} style={{ display: "flex", alignItems: "center", gap: 10, flexWrap: "wrap" }}>
      <span style={{ flex: "1 1 140px", display: "flex", flexDirection: "column", gap: 2 }}>
        <b>{rel.version}</b>
        <span className="small muted">
          {rel.date}{r.kept === rel.file ? ` · ${t("fw.rel.here")}` : ""}
          {rel.page && <> · <a href={rel.page} target="_blank" rel="noreferrer">{t("fw.rel.changes")}</a></>}
        </span>
      </span>
      <button className={`btn${primary ? " primary" : ""}`} disabled={r.busy !== null} aria-label={`${t(r.kept === rel.file ? "fw.rel.use" : "about.download")} ${rel.version}`} onClick={() => void take(rel)}>
        <Icon name="download" size={18} />{t(r.kept === rel.file ? "fw.rel.use" : "about.download")}
      </button>
    </div>
  );
  return (
    <section className="card">
      <h2>{t("fw.rel.title")}</h2>
      {fresh ? <span>{t("fw.rel.new", { v: fresh.version })}</span>
        : list.length && s.caps ? <span className="small muted">{t("fw.rel.latest")}</span>
        : !list.length && <span className="small muted">{t(r.at ? "fw.rel.none" : "fw.rel.never")}</span>}
      {r.error && <div className="banner warn" role="alert">{t(r.error === "offline" ? "fw.rel.offline" : "fw.err.damaged")}</div>}
      {list[0] && row(list[0], !!fresh && !chosen)}
      {list.length > 1 && (
        <details>
          <summary className="small">{t("fw.rel.older")}</summary>
          <div style={{ display: "flex", flexDirection: "column", gap: 12, paddingTop: 12 }}>{list.slice(1).map((x) => row(x, false))}</div>
        </details>
      )}
      {s.transport !== "sim" && (
        <div className="btn-row" style={{ alignItems: "center" }}>
          <button className="btn small" disabled={r.busy !== null} onClick={() => void releases.check(true)}>{t("fw.rel.check")}</button>
          {r.at > 0 && <span className="small muted">{t("fw.rel.checked", { d: new Date(r.at).toLocaleString() })}</span>}
        </div>
      )}
    </section>
  );
}

export function FirmwareScreen() {
  const { t } = useT();
  const s = useDrone();
  const vp = useViewport();
  const f = useSyncExternalStore(fwSession.subscribe, fwSession.get);
  const errorText = useErrorText();
  const input = useRef<HTMLInputElement>(null);
  const [ask, setAsk] = useState<"ble" | "usb" | "simUsb" | null>(null);
  const caps = s.caps, image = f.file?.image;
  const busy = running(f.run);
  const connected = s.link === "connected" && !!caps;
  const armed = s.flight?.arm === ArmState.ARMED;
  const tooOld = connected && !fwAtLeast(caps?.fw, SINCE) && s.transport !== "sim";
  const batteryLow = connected && !!s.power && s.power.pct < LOW_BATTERY;
  const installed = caps?.fw.join(".");
  const older = !!image && !!caps && !fwAtLeast(image.version.split(".").map(Number), caps.fw);
  const sim = s.transport === "sim";
  const usb = usbAvailable();
  const downloading = logsSession.get().job?.state === "running";

  const choose = async (file: File | undefined) => {
    if (file) fwSession.load(file.name, new Uint8Array(await file.arrayBuffer()));
    if (input.current) input.current.value = "";           // the same file again is a new choice
  };
  const start = (link: "ble" | "usb" | "simUsb") => {
    setAsk(null);
    if (link === "ble") return void fwSession.overBluetooth();
    fwSession.overUsb(link === "simUsb").catch((e: LinkError) => toast(t(e.code === "notFound" ? "logs.err.noPort" : "logs.err.usbOpen"), "warn"));
  };

  const result = f.run.step === "done" ? (
    <section className="card accent" role="status">
      <div style={{ display: "flex", alignItems: "center", gap: 10 }}><Dot state="ok" /><b style={{ flex: 1 }}>{t("fw.done", { v: f.run.version })}</b></div>
      <div className="btn-row"><button className="btn primary" onClick={fwSession.close}>{t("common.close")}</button></div>
    </section>
  ) : f.run.step === "failed" ? (
    <section className="card" role="alert" style={{ borderColor: "var(--crit)" }}>
      <b>{errorText(f.run.error)}</b>
      {!f.run.restarted && <span className="small muted">{t("fw.untouched")}</span>}
    </section>
  ) : null;

  return (
    <div className="page">
      <header className="topbar">
        <a className={vp.wide ? "btn" : "btn icon"} href={s.link !== "idle" ? "#/settings/about" : "#/connect"} aria-label={t("common.back")}><Icon name="back" />{vp.wide && t("common.back")}</a>
        {vp.wide && <Mark />}
        <h1 style={{ flex: 1 }}>{t("about.update")}</h1>
        {vp.wide && <span className="small muted">{caps?.name ?? t("link.notConnected")}</span>}
      </header>
      <main className="content" style={{ maxWidth: 720 }}>
        {busy ? <Progress run={f.run} /> : result}
        {!busy && f.run.step !== "done" && (
          <>
            <Releases chosen={!!image} />
            <section className="card">
              <h2>{t("fw.file")}</h2>
              <span className="small muted">{t("fw.fileHint")}</span>
              {f.fileError && <div className="banner crit" role="alert">{errorText(f.fileError)}</div>}
              {f.file && image && (
                <dl className="facts">
                  <div><dt>{t("fw.name")}</dt><dd style={{ overflowWrap: "anywhere" }}>{f.file.name}</dd></div>
                  <div><dt>{t("fw.version")}</dt><dd>{image.version}</dd></div>
                  <div><dt>{t("about.installed")}</dt><dd>{installed ?? "–"}</dd></div>
                  <div><dt>{t("logs.size")}</dt><dd>{Math.round(image.data.length / 1024)} kB</dd></div>
                </dl>
              )}
              {older && <div className="banner warn">{t("fw.older")}</div>}
              <input ref={input} type="file" accept=".bin,application/octet-stream" hidden aria-label={t("fw.choose")} onChange={(e) => void choose(e.target.files?.[0])} />
              <div className="btn-row">
                <button className="btn" onClick={() => input.current?.click()}><Icon name="download" size={18} />{t(image ? "fw.chooseOther" : "fw.choose")}</button>
              </div>
            </section>
            {image && (
              <section className="card">
                <h2>{t("fw.send")}</h2>
                {armed && <div className="banner warn">{t("fw.armed")}</div>}
                {tooOld && <div className="banner warn">{t("fw.tooOld")}</div>}
                {batteryLow && <div className="banner warn">{t("fw.battery", { n: Math.round(s.power!.pct) })}</div>}
                {!connected && <span className="small muted">{t("fw.connect")}</span>}
                <div className="btn-row">
                  <button className="btn primary" disabled={!connected || onTheGround(s) || armed || tooOld || downloading} onClick={() => setAsk("ble")}><Icon name="bt" size={18} />{t("fw.overBt")}</button>
                  {usb && <button className="btn" disabled={armed || downloading} onClick={() => setAsk("usb")}><Icon name="usb" size={18} />{t("fw.overUsb")}</button>}
                  {sim && <button className="btn" disabled={armed || downloading} onClick={() => setAsk("simUsb")}><Icon name="sim" size={18} />{t("fw.simUsb")}</button>}
                </div>
                {!usb && <span className="small muted">{t("fw.usbWhere")}</span>}
              </section>
            )}
          </>
        )}
      </main>
      {ask && image && <Confirm title={t("fw.askTitle", { v: image.version })} body={t("fw.askBody")} yes={t("fw.start")} onNo={() => setAsk(null)} onYes={() => start(ask)} />}
    </div>
  );
}
