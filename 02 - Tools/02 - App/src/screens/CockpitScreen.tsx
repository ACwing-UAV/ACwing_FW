import { ceilingShown } from "../link/indoorRules";
import { useEffect, useRef, useState } from "react";
import { useT } from "../i18n";
import { drone } from "../link/drone";
import { ArmState, AutoAction, FlightMode, InputSource, SENSOR, BattWarn, FS, FF } from "../protocol/ids";
import { attachKeyboard, gamepad, keyboardAxes, sticksToAxes, ThrottleArbiter, toRc } from "../input/controls";
import { go, useDrone, useSettings, useViewport } from "../ui/hooks";
import { Icon, Mark } from "../ui/icons";
import { HoldButton, SlideToConfirm, toast, useCommand } from "../ui/kit";
import { onGripLoss } from "../input/gripLoss";
import { BatteryIcon, HeadingTape, HorizonBackdrop, Hud, MiniCompass, Stick } from "../ui/flightWidgets";
import { CockpitArm } from "../preflight/ArmGate";
import { LinkBadge, LinkFrame, useLinkAdvice } from "../ui/LinkBadge";
import { fmt } from "../ui/format";
import { geometry, stickSize as stickSizeOf, upright } from "../ui/cockpitGeometry";
import { pausedOf, PausedActions, PausedBanner } from "../ui/ResumePanel";
import { ValueTape } from "../ui/tape";
import { CockpitMapLayer, useCockpitMap } from "../map/CockpitMapLayer";

type XY = { x: number; y: number };

export function CockpitScreen() {
  const { t } = useT();
  const s = useDrone();
  const st = useSettings();
  const vp = useViewport();
  const run = useCommand();
  const [left, setLeft] = useState<XY>({ x: 0, y: 0 });
  const [right, setRight] = useState<XY>({ x: 0, y: 0 });
  const [modePick, setModePick] = useState(false);
  const [portraitOk, setPortraitOk] = useState(false);
  const [rcHeld, setRcHeld] = useState(false);
  const [atRest, setAtRest] = useState(true);
  const [touchL, setTouchL] = useState(false);
  const [touchR, setTouchR] = useState(false);
  const [mapOn, setMapOn] = useState(false);
  const mapReady = useCockpitMap() === "ready" && st.map;

  const f = s.flight;
  const caps = s.caps;
  const gps = !!(caps && caps.sensors & SENSOR.GNSS);
  const flow = !!(caps && caps.sensors & SENSOR.FLOW);
  const armed = f?.arm === ArmState.ARMED;
  /** the map in the place of the horizon */
  const map = gps && mapOn && mapReady;
  const inAir = !!f && !!(f.flags & 1);
  const holdMode = !f || f.mode === FlightMode.ALT_HOLD || f.mode === FlightMode.POS_HOLD;
  const radio = f?.input === InputSource.ELRS;
  const beginner = drone.param("beginner") > 0.5;
  const indoor = drone.indoorRules;
  const compact = vp.compactCockpit;
  /** the pilot has no control: sticks locked, "Resume control" in the middle */
  const paused = pausedOf(s, indoor);
  const pausedRef = useRef(false);
  pausedRef.current = !!paused;
  const connected = s.link !== "idle";
  // no fresh data (silent or closed link): the attitude shown is old, grey it out
  const stale = s.link === "lost" || s.link === "reconnecting" ? " stale" : "";

  // ---- battery (firmware 0.5.0, HANDOVER_APP §3) ----
  const p0 = s.power;
  const cells = p0?.cells || caps?.cells || 0; // CAPS.cells may be 0 until the pack is detected
  const battFs = armed && !!f && !!(f.failsafe & FS.BATTERY);
  /** EMERGENCY: landing locked until disarm; modes, HOLD, RTH and TAKEOFF are refused, only KILL works */
  const battLock = armed && (p0?.warn ?? 0) >= BattWarn.EMERGENCY;
  const monitorLost = s.battMonitorLostAt !== null;
  const needCapacity = armed && !!p0 && p0.remainS === null && !!(caps && caps.sensors & SENSOR.CURRENT) && drone.param("battCapacity") < 1;
  const lockTitle = battLock ? t("cockpit.battLocked") : undefined;

  // ---- end of a flight: offer the log download (Bluetooth, last flight) ----
  const [logPrompt, setLogPrompt] = useState(false);
  const wasArmed = useRef(armed);
  useEffect(() => {
    if (wasArmed.current && !armed && caps && caps.sensors & SENSOR.FLASH_LOG && drone.param("logMode") >= 0.5) {
      setLogPrompt(true);
      const id = setTimeout(() => setLogPrompt(false), 20000);
      wasArmed.current = armed;
      return () => clearTimeout(id);
    }
    if (armed) setLogPrompt(false);
    wasArmed.current = armed;
  }, [armed, caps]);

  // throttle stick: springs to centre in the hold modes, stays put (and starts at the bottom) otherwise.
  // Entering ACRO / ANGLE in the air the stick goes to the centre, not to the bottom: in these modes
  // it is the collective (firmware: thrust = (stick + 1) / 2), and the bottom would cut the motors.
  const throttleIsLeft = st.stickMode === 2;
  // the sticks as they are now, for the RC frames: known at once, not at the next render
  const sticks = useRef<{ left: XY; right: XY }>({ left: { x: 0, y: 0 }, right: { x: 0, y: 0 } });
  const moveLeft = (v: XY) => { sticks.current.left = v; setLeft(v); };
  const moveRight = (v: XY) => { sticks.current.right = v; setRight(v); };
  const moveThrottle = (y: number) => (throttleIsLeft ? moveLeft({ ...sticks.current.left, y }) : moveRight({ ...sticks.current.right, y }));
  const prevHold = useRef(holdMode);
  const inAirRef = useRef(inAir);
  inAirRef.current = inAir;
  const holdRef = useRef(holdMode);
  holdRef.current = holdMode;
  const thrArb = useRef(new ThrottleArbiter());
  /** throttle that neither climbs nor falls: the centre; for a collective on the ground, the bottom */
  const restThr = () => (holdRef.current || inAirRef.current ? 0 : -1);
  useEffect(() => {
    if (prevHold.current !== holdMode) {
      prevHold.current = holdMode;
      const y = restThr();
      moveThrottle(y);
      thrArb.current.reset(y);          // keyboard and gamepad start from the same place, not from their own rest
    }
  }, [holdMode, throttleIsLeft]);
  useEffect(() => {
    // cockpit opened again in flight (from Settings) in ACRO / ANGLE: the centre too, the bottom would cut the motors
    const y = restThr();
    if (!holdMode) moveThrottle(y);
    thrArb.current.reset(y);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  /** the throttle of every source at rest, the touch stick too, from this frame on */
  const restAll = () => {
    const y = restThr();
    moveThrottle(y);
    thrArb.current.reset(y);
    drone.restRc(y * 1000);
  };

  useEffect(() => { if (paused) thrArb.current.reset(restThr()); }, [!!paused]);   // eslint-disable-line react-hooks/exhaustive-deps

  // stream RC at 25 Hz while the cockpit is open: read here at every drawn frame, sent by the link timer (rcGate.ts)
  useEffect(() => {
    let raf = 0;
    let tPrev = 0;
    const loop = (t: number) => {
      const dt = tPrev ? (t - tPrev) / 1000 : 0;
      tPrev = t;
      const g = gamepad();
      const pad = g ? sticksToAxes(g.left, g.right, appMode()) : null;
      if (thrArb.current.padGone(pad && pad.throttle)) {
        restAllRef.current();
        if (drone.gamepadLost()) toast(tRef.current("cockpit.padLost"), "warn");
      }
      const touch = sticksToAxes(sticks.current.left, sticks.current.right, appMode());      // after restAll()
      const keys = keyboardAxes();
      const thr = thrArb.current.step(touch.throttle, pad ? pad.throttle : null, keys.throttle, holdRef.current, dt);
      drone.setRc(toRc(pad ? [touch, pad, keys] : [touch, keys], currentSettings(), thr), restThr() * 1000);
      setRcHeld(drone.gate?.held ?? false);
      setAtRest(drone.gate?.atRest ?? true);
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    const detach = attachKeyboard({
      KeyT: () => run(drone.takeoff(drone.param("takeoffAlt"))),
      KeyL: () => run(drone.land()),
      KeyH: () => drone.hasGps && drone.goesHome && run(drone.rth()),
      Space: () => !pausedRef.current && run(drone.hold()),      // it would stop a landing without giving control back
    });
    // window without focus, page hidden, phone turned: neutral at once, not at the next frame (there may be none).
    // The sticks centre themselves (Stick); the keyboard collective is reset here.
    const offGrip = onGripLoss(() => {
      const y = restThr();
      thrArb.current.reset(y);
      drone.restRc(y * 1000);
    });
    return () => {
      cancelAnimationFrame(raf);
      offGrip();
      detach();
      drone.closeSticks();
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  const restAllRef = useRef(restAll);
  restAllRef.current = restAll;
  const tRef = useRef(t);
  tRef.current = t;
  const settingsRef = useRef(st);
  settingsRef.current = st;
  const appMode = () => settingsRef.current.stickMode;
  const currentSettings = () => settingsRef.current;

  const setMode = (m: number) => {
    setModePick(false);
    run(drone.setMode(m));
  };

  // a change of mode ends a landing: without control only "Resume control" may do that
  const noMode = battLock || !!paused;
  const modes = [
    { m: FlightMode.ACRO, dis: beginner || noMode || indoor },
    { m: FlightMode.ANGLE, dis: noMode },
    { m: FlightMode.ALT_HOLD, dis: noMode },
    { m: FlightMode.POS_HOLD, dis: (!gps && !flow) || noMode },
  ];
  const att = s.attitude ?? { rollRight: 0, pitchUp: 0, yaw: 0 };
  const heading = f?.headingDeg ?? 0;
  // yaw reference: magnetic interference from the estimator, home bearing once the drone has a home
  const magBad = !!(s.system && s.system.estFlags & 8);
  const homeBearing = gps && f && f.flags & FF.HOME_SET ? f.homeBearingDeg : null;
  const hudW = compact ? 260 : Math.min(520, vp.w * 0.46);
  const hudH = (hudW * 340) / 520;
  // compass: bottom-right corner of the HUD box on wide screens, left of the HUD on phones (free of the ladder)
  const cmpSize = compact ? 76 : Math.max(84, Math.min(116, hudW * 0.22));
  const cmpPos = compact
    ? { left: `calc(50% - ${hudW / 2 + cmpSize + 8}px)`, top: `calc(50% - ${cmpSize / 2}px)` }
    : { left: `calc(50% + ${hudW / 2 - cmpSize}px)`, top: `calc(46% + ${hudH / 2 - (cmpSize * 134) / 120}px)` };
  const p = s.power;
  const tof = s.nav?.tofM ?? null;
  const ceiling = ceilingShown(indoor, drone.param("gfCeiling"), drone.param("gfMaxAlt"));

  const advice = useLinkAdvice(indoor && armed);
  const statusLine = () => {
    if (advice) return advice.text;
    if (!caps) return t("telemetry.noData");
    const ekf = s.system ? (s.system.estFlags & 1 ? t("cockpit.ekfOk") : t("cockpit.ekfBad")) : t("cockpit.ekfOk");
    if (!gps) return `${t("cockpit.indoorStatus")} · ${ekf}`;
    const comp = s.system && s.system.estFlags & 8 ? t("cockpit.compassBad", { p: s.system.magInterfPct }) : t("cockpit.compassOk");
    return `${ekf} · ${comp} · ${t(drone.goesHome ? "cockpit.geofenceGps" : "cockpit.geofence", { d: Math.round(drone.param("gfMaxAlt")), r: Math.round(drone.param("gfMaxDist")) })}`;
  };
  const statusDot = advice ? advice.color : s.link === "lost" || (f && f.failsafe) ? "var(--crit)" : s.system && s.system.estFlags & 8 ? "var(--warn)" : "var(--ok)";

  const stickSize = stickSizeOf(vp);
  const throttleTags = { top: t("cockpit.up"), bottom: t("cockpit.down") };
  const leftStick = (
    <Stick size={stickSize} value={left} onChange={moveLeft} locked={!!paused} onTouch={setTouchL} label={st.stickMode === 2 ? t("cockpit.leftStick") : t("cockpit.leftStickM1")}
      springY={!throttleIsLeft || holdMode} restY={throttleIsLeft ? restThr() : 0} tags={throttleIsLeft ? throttleTags : { top: t("cockpit.fwd") }} />
  );
  const rightStick = (
    <Stick size={stickSize} value={right} onChange={moveRight} locked={!!paused} onTouch={setTouchR} label={st.stickMode === 2 ? t("cockpit.rightStick") : t("cockpit.rightStickM1")}
      springY={throttleIsLeft || holdMode} restY={throttleIsLeft ? 0 : restThr()} tags={throttleIsLeft ? { top: t("cockpit.fwd") } : throttleTags} />
  );

  const armControl = armed ? (
    <SlideToConfirm compact={compact} armed label={compact ? t("cockpit.armed") : t("cockpit.slideToDisarm")} aria={t("cockpit.slideToDisarmAria")} onConfirm={() => run(drone.disarm())} />
  ) : indoor && connected && caps ? <CockpitArm compact={compact} /> : (
    <SlideToConfirm compact={compact} label={t("connect.slideToArm")} aria={t("connect.slideToArmAria")} onConfirm={() => run(drone.arm())} disabled={!connected} />
  );

  const home = connected && drone.goesHome;
  const canLaunch = !armed && connected && !indoor;
  // two columns: take-off, land and pause, plus the hand launch and the return where they are offered
  const oddActions = canLaunch === (home);
  const actions = (
    <div className="ck-actions">
      <button className="btn" onClick={() => run(drone.takeoff(drone.param("takeoffAlt")))} disabled={!armed || inAir || battLock} title={lockTitle}><Icon name="up" size={18} />{t("cockpit.autoTakeoff")}</button>
      {armed && inAir && !battLock && !indoor && (
        <div className="ck-flip" role="group" aria-label={t("cockpit.flip")}>
          <span className="small muted">{t("cockpit.flip")}</span>
          {([[2, "up", "cockpit.flipFwd"], [3, "down", "cockpit.flipBack"], [1, "arrowL", "cockpit.flipLeft"], [0, "arrowR", "cockpit.flipRight"]] as const).map(([ax, icon, key]) => (
            <HoldButton key={ax} ms={800} onHold={() => run(drone.flip(ax))} className="btn icon" label={`${t(key)}, ${t("cockpit.flipHold")}`}>
              <Icon name={icon} size={18} />
            </HoldButton>
          ))}
        </div>
      )}
      {canLaunch && (
        <HoldButton ms={1500} onHold={() => run(drone.launch())} className="btn" label={`${t("cockpit.launch")}, ${t("cockpit.launchHold")}`}>
          <Icon name="up" size={18} />{t("cockpit.launch")}
        </HoldButton>
      )}
      <button className="btn" onClick={() => run(drone.land())} disabled={!inAir}><Icon name="land" size={18} />{t("cockpit.autoLand")}</button>
      {home && <button className="btn warn" onClick={() => run(drone.rth())} disabled={!inAir || noMode} title={lockTitle}><Icon name="home" size={18} />{t("cockpit.rth")}</button>}
      <button className="btn" onClick={() => run(drone.hold())} disabled={!inAir || noMode} title={lockTitle} style={oddActions ? { gridColumn: "span 2" } : undefined}><Icon name="pause" size={18} />{t("cockpit.pause")}</button>
    </div>
  );

  const autoChip = f && f.auto !== AutoAction.NONE ? <span className="chip auto">{t(`auto.${f.auto}`)}</span> : null;
  // hand launch (ADR 0011): in the hand with the motors stopped; the gesture and the one rule that protects the hand
  const launchReady = !!f && f.auto === AutoAction.LAUNCH && !inAir;

  // the motor stop is not here: KillOverlay (App.tsx) puts it beside the sticks, or in the bar at the bottom
  if (upright(vp) && (armed || !portraitOk)) {
    return (
      <div className="page ck-rotate">
        <Mark />
        {armed && inAir && <h2>{t("flight.rotate")}</h2>}
        <p>{t(armed && inAir && holdMode ? "flight.rotateBody" : "cockpit.rotateHint")}</p>
        {!armed && (
          <div className="btn-row" style={{ justifyContent: "center" }}>
            <a className="btn" href="#/connect">{t("common.back")}</a>
            <button className="btn primary" onClick={() => setPortraitOk(true)}>{t("common.continue")}</button>
          </div>
        )}
      </div>
    );
  }

  const takeoff = () => run(drone.takeoff(drone.param("takeoffAlt")));
  const pausedBanner = paused && s.kill.phase === "idle" && <PausedBanner s={s} paused={paused} />;
  const pausedActions = paused && <PausedActions s={s} paused={paused} sticksFree={atRest && !touchL && !touchR} />;
  // phone: between the two KILL buttons only what the pilot needs now
  const centreActions = pausedActions ? pausedActions : !armed || !inAir ? <div className="ck-arm">{armControl}</div> : (
    <>
      <button className="act" onClick={() => run(drone.land())}><Icon name="land" size={22} stroke={2.2} />{t("cockpit.land")}</button>
      {home && <button className="act" aria-label={t("cockpit.rthLong")} disabled={battLock} title={lockTitle} onClick={() => run(drone.rth())}><Icon name="home" size={22} />{t("cockpit.rthShort")}</button>}
      <button className="act" disabled={battLock} title={lockTitle} onClick={() => run(drone.hold())}><Icon name="pause" size={22} />{t("cockpit.hover")}</button>
    </>
  );

  return (
    <div className={`cockpit${compact ? " compact" : ""}${map ? " on-map" : ""}`} style={geometry(vp)}>
      <header className="ck-top">
        {!compact ? <a href="#/connect" aria-label={t("common.back")} style={{ display: "flex" }}><Mark /></a>
          : !armed && <a className="btn icon" href="#/connect" aria-label={t("common.back")}><Icon name="back" /></a>}
        <div className="name">
          <b>{caps?.name ?? s.deviceName ?? "ACwing"}</b>
          <span className="small muted">{caps ? `FC rev ${caps.hwRev} · ${cells || "?"}S · ${t(`about.frames.${caps.frame}`)}` : ""}</span>
        </div>
        <span className={`chip ${armed ? "armed" : "disarmed"}`}>{armed ? t("cockpit.armed") : t("cockpit.disarmed")}</span>
        <button className="chip mode" onClick={() => setModePick((v) => !v)} aria-expanded={modePick} style={{ cursor: "pointer" }}>
          {f ? t(`modes.${f.mode}`) : "–"} <Icon name="down" size={12} stroke={2.4} />
        </button>
        {autoChip}
        {launchReady && <span className="banner warn" role="status">{t("cockpit.launchReady")}</span>}
        <span className="spacer" style={{ flex: 1 }} />
        {indoor && caps && <LinkBadge />}
        {s.system && s.system.lq !== null && <div className="ck-stat full"><span className="k">{t("cockpit.linkElrs")}</span><span className="v">LQ {s.system.lq}% · {s.system.rssi} dBm</span></div>}
        {s.system && s.system.lq !== null && compact && <span className="num small">LQ {s.system.lq}%</span>}
        <div className="ck-stat full"><span className="k">{t("cockpit.linkBle")}</span><span className="v">{s.rssi !== null ? `${s.rssi} dBm` : "–"} · {(s.rxBytesPerS / 1000).toFixed(1)} kB/s</span></div>
        {gps ? (
          <div className="ck-stat full"><span className="k">{t("cockpit.gnss")}</span><span className="v">{s.nav ? `${s.nav.fix === 3 ? "3D" : s.nav.fix === 2 ? "2D" : "–"} · ${s.nav.sats} sat · PDOP ${s.nav.hdop.toFixed(1)}` : "–"}</span></div>
        ) : (
          <div className="ck-stat full"><span className="k">{t("cockpit.flow")}</span><span className="v">{s.nav?.flowQ != null ? `${s.nav.flowQ}%` : "–"}</span></div>
        )}
        {compact && (armed || vp.w >= 740) && <span className="num small">{gps ? `GNSS ${s.nav?.sats ?? "–"}` : `${t("cockpit.flow")} ${s.nav?.flowQ ?? "–"}%`}</span>}
        <div className="ck-stat"><span className="k full">{t("cockpit.flightTime")}</span><span className="v">{fmt.mmss(f?.flightTimeS ?? 0)}</span></div>
        <div className="batt">
          <BatteryIcon pct={p?.pct ?? 0} warn={p?.warn ?? 0} />
          <div style={{ display: "flex", flexDirection: "column", gap: 1 }}>
            <b>{p ? `${p.pct}%` : "–"}</b>
            {!compact && <span className="small muted">{p ? `${p.vbatV.toFixed(2)} V · ${p.currentA.toFixed(1)} A` : ""}</span>}
          </div>
        </div>
        {(!compact || (!armed && vp.w >= 740)) && <a className="btn icon" href="#/telemetry" aria-label={t("icons.telemetry")}><Icon name="pulse" /></a>}
        {(!compact || !armed) && <a className="btn icon" href="#/settings" aria-label={t("icons.settings")}><Icon name="gear" /></a>}
      </header>

      {modePick && (
        <div className="ck-modepick" role="group" aria-label={t("cockpit.flightMode")}>
          {modes.map(({ m, dis }) => (
            <button key={m} className="btn small" aria-pressed={f?.mode === m} disabled={dis} onClick={() => setMode(m)}
              style={f?.mode === m ? { background: "var(--select)", color: "var(--select-ink)", borderColor: "var(--select)" } : undefined}>{t(`modes.${m}`)}</button>
          ))}
        </div>
      )}

      {radio && <div className="override banner warn" style={{ top: compact ? 100 : 130, zIndex: 3 }}>{t("cockpit.radioOverride")}</div>}
      {(battFs || battLock || (monitorLost && armed)) && (
        <div className="override banner crit" role="alert" style={{ top: compact ? 100 : 130, zIndex: 5, alignItems: "center" }}>
          <span style={{ flex: 1 }}>
            {monitorLost && !battFs && !battLock ? t("cockpit.battMonitorLost")
              : battLock ? t("cockpit.battEmergency")
              : f!.auto === AutoAction.LAND ? t("cockpit.battLanding")
              : f!.auto === AutoAction.RTH ? t("cockpit.battRth")
              : t("cockpit.battLandSoon")}
          </span>
          {battFs && !battLock && !paused && (f!.auto === AutoAction.LAND || f!.auto === AutoAction.RTH) && (
            <button className="btn small" onClick={() => run(drone.setMode(f!.mode))}>{t("cockpit.takeControl")}</button>
          )}
        </div>
      )}
      {logPrompt && !armed && (
        <div className="override banner" role="status" style={{ top: compact ? 100 : 130, zIndex: 3, alignItems: "center" }}>
          <Icon name="log" size={18} />
          <span style={{ flex: 1 }}>{t("logs.flightSaved")}</span>
          <a className="btn small primary" href="#/logs/last">{t("logs.downloadThis")}</a>
          <button className="btn small" aria-label={t("common.close")} onClick={() => setLogPrompt(false)}><Icon name="close" size={14} /></button>
        </div>
      )}
      {rcHeld && !radio && !paused && (
        <div className="override banner warn" role="alert" style={{ top: compact ? 100 : 130, zIndex: 4 }}>{t("cockpit.centreSticks")}</div>
      )}
      {(s.link === "lost" || s.link === "reconnecting") && paused?.kind !== "offline" && (
        <div className="override banner crit" role="alert" style={{ top: compact ? 54 : 70, zIndex: 4 }}>
          <span>{t(s.link === "reconnecting" ? "link.reconnecting" : "link.lost")}{armed && s.kill.phase === "idle" && <span style={{ display: "block" }}>{t("kill.stillWorks")}</span>}</span>
        </div>
      )}

      {indoor && armed && !radio && <LinkFrame />}
      {gps && <CockpitMapLayer visible={map} />}
      {gps && mapReady && (
        <button className="btn icon ck-map-btn" aria-pressed={map} aria-label={t("map.title")} title={t("map.title")} onClick={() => setMapOn((v) => !v)}><Icon name="map" /></button>
      )}
      {!map && <div className={`hud horizon${stale}`}><HorizonBackdrop rollRight={att.rollRight} pitchUp={att.pitchUp} width={hudW} /></div>}
      {!compact && <div className="tape"><HeadingTape heading={heading} width={hudW} /></div>}
      {!map && <div className={`hud${stale}`}><Hud rollRight={att.rollRight} pitchUp={att.pitchUp} width={hudW} /></div>}
      {(!compact || gps) && !map && (
        <div className="ck-compass" style={cmpPos}>
          <MiniCompass heading={heading} homeBearing={homeBearing} magBad={magBad} size={cmpSize}
            labels={{ n: t("cockpit.dir.n"), e: t("cockpit.dir.e"), s: t("cockpit.dir.s"), w: t("cockpit.dir.w"), mag: t("cockpit.mag") }} />
        </div>
      )}

      {compact ? (
        <>
          <div className="ck-mini">
            <div><div className="k">{t("cockpit.short.speed")}</div><div className="v">{fmt.speed(f?.groundSpeedMs)}</div></div>
            {gps ? <div><div className="k">{t("cockpit.short.home")}</div><div className="v">{fmt.dist(f?.homeDistM)}</div></div>
              : <div><div className="k">{t("cockpit.ceiling")}</div><div className="v">{fmt.alt(ceiling)}</div></div>}
          </div>
          {/* phone landscape: narrow altitude and climb tapes at the side margins (design notes) */}
          <div className="ck-ctape l">
            <ValueTape width={64} height={154} value={f ? fmt.altNum(gps ? f.altRelM : tof ?? f.altRelM) : null} min={0} label={t("cockpit.short.alt")} unit={fmt.altUnit()}
              {...(fmt.altUnit() === "ft" ? { step: 1, majorEvery: 5, pxPerUnit: 10 } : { step: 0.5, majorEvery: 2, pxPerUnit: 40 })} />
          </div>
          <div className="ck-ctape r">
            <ValueTape width={64} height={154} value={f ? fmt.speedNum(f.vzMs) : null} signed label={t("cockpit.short.climb")} unit={fmt.speedUnit()}
              {...(fmt.speedUnit() === "mph" ? { step: 1, majorEvery: 2, pxPerUnit: 16 } : { step: 0.5, majorEvery: 2, pxPerUnit: 40 })} />
          </div>
          <div className="ck-slot">
            {armed && !inAir && <button className="btn primary" disabled={battLock} title={lockTitle} onClick={takeoff}><Icon name="up" size={18} />{t("cockpit.autoTakeoff")}</button>}
            {pausedBanner || <div className="ck-status" role="status"><span className="dot" style={{ background: statusDot }} /><span className="txt">{statusLine()}</span></div>}
          </div>
          <div className="ck-mid">{centreActions}</div>
        </>
      ) : (
        <>
          <section className="ck-left" aria-label={t("telemetry.title")}>
            {/* altitude and climb on tapes (design canvas): the scale scrolls behind a fixed read-out */}
            <div className="ck-tapes">
              <ValueTape height={220} value={f ? fmt.altNum(f.altRelM) : null} min={0} label={t("cockpit.relAlt")} unit={fmt.altUnit()}
                {...(fmt.altUnit() === "ft" ? { step: 1, majorEvery: 5, pxPerUnit: 14 } : { step: 0.5, majorEvery: 2, pxPerUnit: 60 })} />
              <ValueTape height={220} value={f ? fmt.speedNum(f.vzMs) : null} signed label={t("cockpit.vSpeed")} unit={fmt.speedUnit()}
                {...(fmt.speedUnit() === "mph" ? { step: 1, majorEvery: 2, pxPerUnit: 24 } : { step: 0.5, majorEvery: 2, pxPerUnit: 60 })} />
            </div>
            <span className="small muted" style={{ padding: "0 4px" }}>{tof != null ? `ToF ${fmt.alt(tof, 2)}` : `Baro${gps ? " + GNSS" : ""} · ToF ${t("common.outOfRange")}`}</span>
            <div className="ck-card"><span className="k">{t("cockpit.gSpeed")}</span><span className="big">{fmt.speedNum(f?.groundSpeedMs ?? 0).toFixed(1)}<small>{fmt.speedUnit()}</small></span></div>
            {gps ? (
              <div className="ck-card" style={{ flexDirection: "row", alignItems: "center", gap: 12 }}>
                <svg width="44" height="44" viewBox="0 0 44 44" aria-hidden="true">
                  <circle cx="22" cy="22" r="20" fill="none" stroke="var(--line-3)" strokeWidth="1.5" />
                  <g transform={`rotate(${(f?.homeBearingDeg ?? 0) - heading} 22 22)`}><path d="M22 6 L28 30 L22 25 L16 30 Z" fill="var(--accent)" /></g>
                </svg>
                <div style={{ display: "flex", flexDirection: "column", gap: 2 }}>
                  <span className="k">{t("cockpit.home")}</span>
                  <span className="num" style={{ fontSize: 22, fontWeight: 700 }}>{fmt.dist(f?.homeDistM)}</span>
                  <span className="small muted">{t("cockpit.homeDetail", { brg: Math.round(f?.homeBearingDeg ?? 0), eta: fmt.mmss(f?.rthEtaS) })}</span>
                </div>
              </div>
            ) : (
              <div className="ck-card"><span className="k">{t("cockpit.ceiling")}</span><span className="big">{fmt.altNum(ceiling).toFixed(1)}<small>{fmt.altUnit()}</small></span>{indoor && <span className="small muted">{t("cockpit.indoorStatus")}</span>}</div>
            )}
            {s.motors && (
              <div className="ck-card ck-motors">
                <span className="k">{s.motors.motors.some((m) => m.rpm !== null) ? t("cockpit.motorsRpm") : t("cockpit.motorsOut")}</span>
                <div style={{ display: "grid", gridTemplateColumns: "repeat(2, minmax(0,1fr))", gap: 6 }} className="num">
                  {s.motors.motors.map((m, i) => <span key={i}>M{i + 1} · {m.rpm !== null ? `${(m.rpm / 1000).toFixed(1)}k` : `${m.outPct}%`}</span>)}
                </div>
              </div>
            )}
          </section>

          <section className="ck-right" aria-label={t("cockpit.flight")}>
            <div className="ck-card">
              <span className="k">{t("cockpit.flight")}</span>
              {actions}
            </div>
            <div className="grid ck-batt" style={{ gridTemplateColumns: "repeat(2, minmax(0,1fr))", gap: 8 }}>
              <div className="kpi" style={{ padding: "8px 10px" }}><span className="k">{t("cockpit.avgCell")}</span><span className="num" style={{ fontSize: 16, fontWeight: 600 }}>{p ? `${p.cellV.toFixed(2)} V` : "–"}</span></div>
              <div className="kpi" style={{ padding: "8px 10px" }}><span className="k">{t("cockpit.used")}</span><span className="num" style={{ fontSize: 16, fontWeight: 600 }}>{p ? `${p.usedMah} mAh` : "–"}</span></div>
              <div className="kpi" style={{ padding: "8px 10px" }}><span className="k">{t("cockpit.remaining")}</span>{needCapacity
                ? <a href="#/settings/safety" className="small" style={{ fontWeight: 600 }}>{t("cockpit.setCapacity")}</a>
                : <span className="num" style={{ fontSize: 16, fontWeight: 600 }}>{p?.remainS != null ? `≈ ${Math.round(p.remainS / 60)} min` : "–"}</span>}</div>
              <div className="kpi" style={{ padding: "8px 10px" }}><span className="k">{gps ? t("cockpit.wind") : "ToF"}</span><span className="num" style={{ fontSize: 16, fontWeight: 600 }}>{gps ? fmt.speed(s.nav?.windMs) : fmt.alt(tof, 2)}</span></div>
            </div>
          </section>

          {/* control bar between the sticks (design canvas): mode, arm; the status line above it */}
          <div className="ck-bottom">
            {pausedBanner}
            <div className="ck-status" role="status">
              <span className="dot" style={{ background: statusDot }} />
              <span>{statusLine()}</span>
              <span style={{ flex: 1 }} />
              {p && p.warn !== BattWarn.OK && <span style={{ color: p.warn >= 2 ? "var(--crit)" : "var(--warn)" }}>{t(`events.${29 + p.warn}`)}</span>}
            </div>
            {pausedActions ? <div className="ck-paused">{pausedActions}</div> : <div className="ck-bar">
              <div className="ck-modes" role="group" aria-label={t("cockpit.flightMode")}>
                {modes.map(({ m, dis }) => (
                  <button key={m} aria-pressed={f?.mode === m} disabled={dis} onClick={() => setMode(m)} title={dis && m === FlightMode.POS_HOLD ? t("cockpit.noPosHold") : undefined}>{t(`modes.${m}`)}</button>
                ))}
              </div>
              <div className="ck-arm">{armControl}</div>
            </div>}
          </div>
        </>
      )}

      <div className="stick-wrap l">{leftStick}<span className="stick-caption">{st.stickMode === 2 ? t("cockpit.throttleYaw") : t("cockpit.pitchYaw")}</span></div>
      <div className="stick-wrap r">{rightStick}<span className="stick-caption">{st.stickMode === 2 ? t("cockpit.pitchRoll") : t("cockpit.throttleRoll")}</span></div>

      {!connected && (
        <div className="modal-back" style={{ background: "rgba(0,0,0,.55)" }}>
          <div className="modal">
            <h2 className="card-title">{t("link.notConnected")}</h2>
            <button className="btn primary" onClick={() => go("connect")}>{t("connect.title")}</button>
          </div>
        </div>
      )}
    </div>
  );
}
