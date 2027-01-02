/**
 * Alerts: drone events become toasts, voice (in the app language) and a
 * vibration; while armed the app also speaks periodic callouts (altitude,
 * battery, flight timer) as configured in Settings > Alerts & voice.
 */
import { unpackGain, unpackLag } from "../stand/standTest";
import { drone, type EventEntry } from "../link/drone";
import { appSettings, type AppSettings } from "../settings/appSettings";
import { LANGS, translate } from "../i18n";
import { AutoAction, EventCode, EventLevel, OP } from "../protocol/ids";
import { GAP_MS, unpackFlightRecord } from "../link/flightRecord";
import { toast } from "../ui/kit";
import { haptic } from "../input/haptics";

/** Which "Warnings" toggle silences an event; codes not listed are always announced. */
const WARN_OF: Record<number, keyof AppSettings["warn"]> = {
  30: "battLow", 24: "gps", 25: "flow", 23: "fence", 40: "compass", 56: "compass", 41: "vibration", 42: "hot", 43: "link",
};
/** Events worth a spoken line even at INFO level. */
const SPOKEN_INFO = new Set([1, 2, 3, 4, 6, 50, 51]);

export function speak(text: string, urgent = false) {
  const st = appSettings.get();
  if (!st.voice || typeof speechSynthesis === "undefined" || !text) return;
  try {
    if (urgent) speechSynthesis.cancel();
    const u = new SpeechSynthesisUtterance(text);
    u.lang = LANGS.find((l) => l.code === st.lang)?.speech ?? "en-GB";
    u.volume = Math.max(0, Math.min(1, st.volume / 100));
    u.rate = 1.05;
    speechSynthesis.speak(u);
  } catch {
    /* speech not available in this webview */
  }
}

const RADIO_OP: Record<number, string> = { [OP.ARM]: "arm", [OP.DISARM]: "disarm", [OP.SET_MODE]: "mode", [OP.KILL]: "kill" };

export function eventText(e: { code: number; text: string; arg?: number }, lang = appSettings.get().lang) {
  const k = `events.${e.code}`;
  if (e.code === EventCode.RADIO_REFUSED && e.arg !== undefined) {
    // arg = op << 8 | reason (firmware rc_switches.c)
    const op = RADIO_OP[(e.arg >> 8) & 0xff];
    const v = translate(lang, k, { op: op ? translate(lang, `alerts.radioOp.${op}`) : "?", why: translate(lang, `reasons.${e.arg & 0xff}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.LAUNCH_ABORTED && e.arg !== undefined) {
    // arg = the reason of launch.c (LN_AB_*)
    const v = translate(lang, k, { why: translate(lang, `alerts.launchAbort.${e.arg}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.FLIP_ABORTED && e.arg !== undefined) {
    // arg = phase << 8 | the reason of flip.c (FL_AB_*)
    const v = translate(lang, k, { why: translate(lang, `alerts.flipAbort.${e.arg & 0xff}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.STAND_ABORTED && e.arg !== undefined) {
    // arg = phase << 8 | the reason of stand.h (SD_AB_*)
    const v = translate(lang, k, { why: translate(lang, `alerts.standAbort.${e.arg & 0xff}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.STAND_NO_MODEL && e.arg !== undefined) {
    const v = translate(lang, k, { why: translate(lang, `alerts.standNoModel.${e.arg & 0xff}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.GUIDED_ENDED && e.arg !== undefined) {
    // arg = why << 8 | order (ADR 0033)
    const v = translate(lang, k, { why: translate(lang, `alerts.guidedEnd.${e.arg >> 8}`) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.STAND_GAIN && e.arg !== undefined) {
    const r = unpackGain(e.arg), v = translate(lang, k, { axis: translate(lang, `stand.${r.axis}`), gain: r.gain, err: r.errPct });
    if (v !== k) return v;
  }
  if (e.code === EventCode.STAND_LAG && e.arg !== undefined) {
    const r = unpackLag(e.arg), v = translate(lang, k, { lag: r.lagMs.toFixed(1), delay: r.delayMs.toFixed(1) });
    if (v !== k) return v;
  }
  if (e.code === EventCode.DISARMED && e.arg) {
    // arg = why (firmware >= 0.16.3, proto_v2.h PV2_DISARM_*); 0 = a command, or an older firmware
    const v = translate(lang, `alerts.disarmCause.${e.arg}`);
    if (v !== `alerts.disarmCause.${e.arg}`) return v;
  }
  if (e.code === EventCode.FLIGHT_RECORD && e.arg !== undefined) {
    const r = unpackFlightRecord(e.arg);
    const why = translate(lang, `alerts.landReason.${r.reason}`);
    const v = translate(lang, k, { s: (r.longestMs / 1000).toFixed(2), n: r.gaps, why });
    if (v !== k) return r.bridgeResets ? v + translate(lang, "alerts.bridgeResets", { n: r.bridgeResets }) : v;
  }
  if (e.code === EventCode.FC_RESTARTED && e.arg !== undefined) {
    const why = translate(lang, `alerts.restartCause.${e.arg >>> 24}`);
    const at = e.arg & 0xffffff;                                  // where in the firmware: for a bug report
    const v = translate(lang, k, { why });
    if (v !== k) return at ? `${v} (0x${at.toString(16)})` : v;
  }
  if (e.code === EventCode.BRIDGE_RESET) {
    const v = translate(lang, k, { n: e.arg ?? 1 });
    if (v !== k) return v;
  }
  if ((e.code === EventCode.MOTOR_STOPPED || e.code === EventCode.MOTOR_HOT) && e.arg) {
    const v = translate(lang, `${k}n`, { n: e.arg });
    if (v !== `${k}n`) return v;
  }
  if (e.code === EventCode.MOTOR_OUT && e.arg) {
    const n = e.arg & 0xff, what = !n ? "turning" : e.arg & 512 ? "land" : e.arg & 256 ? "noHeading" : "on";
    const c = `alerts.motorOut.${what}`, v = translate(lang, c, { n });
    if (v !== c) return v;
  }
  if (e.code === EventCode.IMU_SPARE && e.arg) {
    const c = `alerts.imuSpare.${e.arg}`, v = translate(lang, c);
    if (v !== c) return v;
  }
  if (e.code === EventCode.COMPASS && e.arg !== undefined) {
    const c = `alerts.compass.${e.arg}`, v = translate(lang, c);
    if (v !== c) return v;
  }
  if (e.code === EventCode.GPS_LOST && e.arg === 1) {
    // firmware >= 0.48: the drone does not move the way the compass says
    const v = translate(lang, "alerts.gpsHeading");
    if (v !== "alerts.gpsHeading") return v;
  }
  if (e.code === EventCode.GEOFENCE_BREACH && e.arg === 2) return translate(lang, "alerts.maxDist");
  if (e.code === EventCode.RTH_STOPPED && e.arg) {
    const c = `alerts.rthStopped.${e.arg}`, v = translate(lang, c);
    if (v !== c) return v;
  }
  if (e.code === EventCode.NO_STICKS && e.arg === AutoAction.LAND) return translate(lang, "alerts.noSticksLand");
  if (e.code === EventCode.FLIP_DONE && e.arg !== undefined) {
    const v = translate(lang, k, { cm: e.arg });
    if (v !== k) return v;
  }
  const v = translate(lang, k);
  return v === k ? e.text : v;
}

function onEvent(e: EventEntry) {
  // a flight without gaps is only listed (Telemetry, flight log): the disarm message is enough
  if (e.code === EventCode.FLIGHT_RECORD && unpackFlightRecord(e.arg ?? 0).longestMs <= GAP_MS) return;
  // an order of a program is done: one every few seconds, and its page shows them. Ended by the pilot, or by its landing: no news
  if (e.code === EventCode.GUIDED_DONE || (e.code === EventCode.GUIDED_ENDED && e.level < EventLevel.WARN)) return;
  const st = appSettings.get();
  const w = WARN_OF[e.code];
  const critical = e.level >= EventLevel.ERROR;
  if (w && !st.warn[w] && !critical) return;
  const text = eventText(e);
  // the battery monitor stopping is a pre-flight blocker and, in flight, a critical alert (HANDOVER_APP B4)
  const crit = e.level >= EventLevel.CRITICAL || e.code === EventCode.BATTERY_MONITOR_LOST;
  const level = crit ? "critical" : e.level >= EventLevel.ERROR ? "error" : e.level >= EventLevel.WARN ? "warn" : "info";
  toast(text, level);
  if (e.level >= EventLevel.WARN || SPOKEN_INFO.has(e.code)) speak(text, e.level >= EventLevel.ERROR);
  if (e.level >= EventLevel.WARN && st.vibrate) haptic("warn");
}

let lastAltStep: number | null = null;
let lastBattStep: number | null = null;
let lastMinute = 0;

function callouts() {
  const s = drone.getSnapshot();
  const st = appSettings.get();
  const f = s.flight;
  if (!f || !f.arm) {
    lastAltStep = lastBattStep = null;
    lastMinute = 0;
    return;
  }
  const say = (k: string, v: number) => speak(translate(st.lang, `alerts.say.${k}`, { v }));
  if (st.callAlt) {
    const step = Math.floor(Math.max(0, f.altRelM) / st.callAlt);
    if (lastAltStep !== null && step !== lastAltStep && step > 0) say("alt", step * st.callAlt);
    lastAltStep = step;
  }
  if (st.callBatt && s.power) {
    const step = Math.floor(s.power.pct / st.callBatt);
    if (lastBattStep !== null && step < lastBattStep) say("batt", s.power.pct);
    lastBattStep = step;
  }
  const min = Math.floor(f.flightTimeS / 60);
  if (min > lastMinute) {
    if (st.callTimer === "min" || (st.callTimer === "5" && min === 5)) say("timer", min);
    lastMinute = min;
  }
}

let started = false;
export function startAlerts() {
  if (started) return;
  started = true;
  drone.onEvent(onEvent);
  setInterval(callouts, 500);
}
