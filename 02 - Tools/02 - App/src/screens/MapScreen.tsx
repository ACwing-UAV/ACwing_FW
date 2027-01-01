/**
 * Map page, on the ground: where the drone is or was seen last, and the areas saved for flights without a network.
 *   #/map
 */
import { homePage } from "../link/groundLink";
import { useEffect, useRef, useState } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { centre, grown, type Bounds, type LatLon } from "../map/geo";
import type { MapView } from "../map/mapView";
import { mapTiles } from "../map/tiles";
import type { Area } from "../map/tileStore";
import { flightTrack } from "../map/track";
import { overlay, useAreas } from "../map/useMap";
import { ArmState } from "../protocol/ids";
import { useDrone, useSettings } from "../ui/hooks";
import { Icon } from "../ui/icons";
import { Confirm, toast } from "../ui/kit";
import { FindDrone } from "../ui/FindDrone";

/** gfMaxDist at its largest: a take-off at the edge of the view stays on the saved map */
const MARGIN_M = 500;

const VIEW_KEY = "acwing.map.view.v1";
interface View extends LatLon { zoom: number }
/** nothing known yet: Europe */
const FIRST: View = { lat: 46, lon: 10, zoom: 4 };

function savedView(): View {
  try {
    const v = JSON.parse(localStorage.getItem(VIEW_KEY) ?? "null") as View | null;
    return v && [v.lat, v.lon, v.zoom].every(Number.isFinite) ? v : FIRST;
  } catch {
    return FIRST;
  }
}

const deg = (p: LatLon) => `${p.lat.toFixed(5)}, ${p.lon.toFixed(5)}`;
const mb = (b: number) => `${(b / 1e6).toFixed(1)} MB`;

export function MapScreen() {
  const { t, lang } = useT();
  const s = useDrone(), st = useSettings();
  const areas = useAreas();
  const host = useRef<HTMLDivElement>(null), view = useRef<MapView | null>(null);
  const [state, setState] = useState<"loading" | "ready" | "failed">("loading");
  const [fits, setFits] = useState(false);
  const [job, setJob] = useState<{ done: number; total: number; stop: AbortController } | null>(null);
  const [erase, setErase] = useState<Area | null>(null);
  const connected = s.link !== "idle";
  const armed = connected && s.flight?.arm === ArmState.ARMED;
  const imperial = st.units === "imperial";

  // building the map can stop the page for longer than the drone waits for the app: never with the motors armed
  useEffect(() => {
    if (armed || view.current || !host.current) return;
    let on = true;
    const at = flightTrack.position ?? flightTrack.last, v0: View = at ? { ...at, zoom: 16 } : savedView();
    import("../map/mapView").then(({ MapView }) => {
      if (!on || !host.current) return;
      const moved = () => {
        const v = view.current;
        if (!v) return;
        setFits(mapTiles.fits(grown(v.bounds(), MARGIN_M)));
        try { localStorage.setItem(VIEW_KEY, JSON.stringify({ ...v.centre(), zoom: v.zoom() })); } catch { /* not kept */ }
      };
      view.current = new MapView(host.current, { interactive: true, theme: st.theme, imperial, centre: v0, zoom: v0.zoom, moved });
      moved();
      setState("ready");
    }).catch(() => on && setState("failed"));
    return () => { on = false; };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [armed]);
  useEffect(() => () => { view.current?.destroy(); view.current = null; }, []);
  useEffect(() => view.current?.setLook(st.theme, imperial), [state, st.theme, imperial]);
  useEffect(() => { view.current?.update(overlay(s, areas?.map((a) => a.bounds))); }, [s.nav, s.flight, s.link, state, areas]);   // eslint-disable-line react-hooks/exhaustive-deps

  const stopper = useRef<AbortController | null>(null);
  useEffect(() => () => stopper.current?.abort(), []);
  const save = async (b: Bounds, id?: string) => {
    const stop = (stopper.current = new AbortController());
    setJob({ done: 0, total: 1, stop });
    // ask the browser not to delete the areas when the device is short of space; a no changes nothing
    await navigator.storage?.persist?.().catch(() => false);
    try {
      await mapTiles.save(b, (done, total) => setJob({ done, total, stop }), stop.signal, id);
      toast(t("map.saved"));
    } catch {
      if (!stop.signal.aborted) toast(t("map.saveFailed"), "error");
    }
    setJob(null);
  };

  const seen = connected && flightTrack.position ? null : flightTrack.last;
  const here = flightTrack.position ?? flightTrack.last;
  const pct = job ? Math.round((job.done / job.total) * 100) : 0;
  const day = (iso: string | number) => new Date(iso).toLocaleString(lang, { dateStyle: "medium", timeStyle: "short" });

  return (
    <div className="page map-page">
      <header className="topbar">
        <a className="btn icon" href={homePage(s)} aria-label={t("common.back")}><Icon name="back" /></a>
        <h1>{t("map.title")}</h1>
        <span className="spacer" />
        {here && <button className="btn" disabled={state !== "ready"} onClick={() => view.current?.look(here, 17)}><Icon name="target" size={18} />{t("map.toDrone")}</button>}
      </header>
      <main className="map-main">
        <div className="map-box">
          <div ref={host} className="map-host" role="region" aria-label={t("map.title")} />
          <span className="map-credits">{mapTiles.provider.credits.map((c, i) => <span key={c.url}>{i > 0 && " · "}<a href={c.url} target="_blank" rel="noreferrer">{c.text}</a></span>)}</span>
          {state === "failed" && <div className="banner warn map-note">{t("map.failed")}</div>}
          {armed && state === "loading" && <div className="banner warn map-note">{t("map.armed")}</div>}
        </div>
        <div className="map-side">
          {seen && (
            <section className="card">
              <h2>{t("map.lastSeen")}</h2>
              <span className="num" style={{ fontSize: 18, userSelect: "text", WebkitUserSelect: "text" }}>{deg(seen)}</span>
              <span className="small muted">{seen.name} · {day(seen.at)}</span>
            </section>
          )}
          {connected && drone.canFind && !armed && <section className="card tight"><FindDrone /></section>}
          <section className="card">
            <h2>{t("map.offline")}</h2>
            <span className="small muted">{t("map.offlineHint")}</span>
            {job ? (
              <>
                <div className="progress" role="progressbar" aria-valuenow={pct} aria-valuemin={0} aria-valuemax={100} aria-label={t("map.save")}><span style={{ width: `${pct}%` }} /></div>
                <div className="btn-row"><button className="btn" onClick={() => job.stop.abort()}>{t("common.cancel")}</button></div>
              </>
            ) : (
              <>
                <button className="btn primary" disabled={!fits || armed || state !== "ready"} onClick={() => view.current && void save(grown(view.current.bounds(), MARGIN_M))}><Icon name="download" size={18} />{t("map.save")}</button>
                {!fits && state === "ready" && <span className="small muted">{t("map.zoomIn")}</span>}
              </>
            )}
            {areas?.map((a) => (
              <div className="row map-row" key={a.id}>
                <button className="btn ghost map-area" onClick={() => view.current?.show(a.bounds)}>
                  <span className="label num">{deg(centre(a.bounds))}</span>
                  <span className="small muted">{day(a.savedAt)} · {mb(a.bytes)}</span>
                </button>
                <button className="btn small" disabled={!!job || armed} onClick={() => void save(a.bounds, a.id)}>{t("map.renew")}</button>
                <button className="btn icon" aria-label={t("map.erase")} disabled={!!job} onClick={() => setErase(a)}><Icon name="trash" size={18} /></button>
              </div>
            ))}
          </section>
          <span className="small muted">{t("map.privacy", { name: mapTiles.provider.name })}</span>
        </div>
      </main>
      {erase && <Confirm danger title={t("map.eraseAsk")} body={deg(centre(erase.bounds))} yes={t("map.erase")} onNo={() => setErase(null)}
        onYes={() => { void mapTiles.remove(erase).catch(() => toast(t("map.saveFailed"), "error")); setErase(null); }} />}
    </div>
  );
}
