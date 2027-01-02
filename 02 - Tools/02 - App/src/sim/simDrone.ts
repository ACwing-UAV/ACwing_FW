/**
 * Drone simulator: behaves like the firmware described in HANDOVER_FW.md, so
 * the whole app (and every screen) can be developed and demonstrated without
 * hardware. It speaks the real protocol: it parses CMD bytes and produces
 * encoded frames.
 *
 * Frames: NWU world, FLU body (as the firmware). Flight model: kinematic, with
 * first-order responses – enough for the UI, not for control design.
 */
import { linkCarries } from "../link/groundLink";
import { APP_OLD_MS, AppTime } from "./appTime";
import { packFlightRecord } from "../link/flightRecord";
import { indoorRules, ROOM_LIMIT } from "../link/indoorRules";
import { fwAtLeast } from "../link/fwVersion";
import { goesHome } from "../link/goesHome";
import { SimReturn, fenceCut, fenceSpeed, homeEta } from "./simHome";
import { LAYOUTS, OUT_KEYS, mapOk } from "../protocol/motorLayout";
import { FRAME_VALUES, Frame, frameReady, thrustTop } from "../protocol/frameProfile";
import { NoSticks } from "./noSticks";
import { SimGuided } from "./simGuided";
import { SimFirmware, isFwOp } from "./simFirmware";
import { landsAloneIndoors } from "../link/landsAlone";
import { encodeFrame, Reader } from "../protocol/frame";
import * as M from "../protocol/messages";
import { parseCommand } from "../protocol/commands";
import { LogWriter, LR } from "../log/format";
import {
  FT, OP, AckResult, Reason, FlightMode, ArmState, AutoAction, FS, FF, InputSource, SENSOR, Model,
  BattWarn, EventLevel, EventCode, CalType, CalState, CheckId, CheckState, PARAMS, PARAM_BY_ID, PARAM_BY_KEY, ARM_MAGIC, KILL_MAGIC,
  PROPS_OFF_MAGIC, WIPE_MAGIC, DisarmCause,
} from "../protocol/ids";

export type SimModel = "outdoor" | "indoor";
type LogPortKind = "ble" | "usb";
interface SimLog {
  id: number;
  t0Ms: number;
  w: LogWriter;
  active: boolean;
  /** bytes of a closed log, built once for the reads */
  cache?: Uint8Array;
}

/** battery of the simulated drone */
export const PACK_MAH = 3000;
const D2R = Math.PI / 180;
/** ACRO / ANGLE: collective that holds the drone in a hover (stick centre, as the app's throttle stick) */
const HOVER_THR = 0.5;
const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
const wrap360 = (a: number) => ((a % 360) + 360) % 360;
const wrap180 = (a: number) => ((((a + 180) % 360) + 360) % 360) - 180;
const approach = (v: number, target: number, rate: number, dt: number) => v + (target - v) * Math.min(1, rate * dt);
const noise = (s: number) => (Math.random() * 2 - 1) * s;

interface Cal {
  type: number;
  state: number;
  step: number;
  progress: number;
  quality: number;
  reason: number;
  t: number; // time in the current step, s
  data: M.CalibData;
}

export class SimDrone {
  // ---- identity ----
  readonly model: SimModel;
  readonly outdoor: boolean;
  name: string;
  private sensors: number;
  private cells: number;
  /** motor layout read at start, as ml_boot() of the firmware: [motorLayout, motorOut1..8] */
  private layout: number[] = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  private get nMotors() { return LAYOUTS[this.layout[0]].length; }
  /** the position of the GNSS is used: never indoors (gnss() of fc_int.h) */
  private gpsNav() { return goesHome({ sensors: this.sensors, fw: this.fw }) && !this.indoor(); }
  private canRth() { return this.gpsNav() && this.homeSet; }
  private rth = new SimReturn();
  private rthOn = false;
  private sticksWait = false;   // pushed when the return or the hover at the limit began: they cancel it after the centre
  private atFence = false;
  private homeIn() {
    return { n: this.posN, e: this.posE, alt: this.alt, rthAlt: this.p("rthAlt"), maxAlt: this.ceiling().m, vMax: this.p("maxHSpeed"), climb: this.p("maxClimb") };
  }
  /** gfMaxDist, fc_home.c: the modes without a position go to POS_HOLD near the limit; gfAction at the limit */
  private stepFence() {
    const d = Math.hypot(this.posN, this.posE), room = this.p("gfMaxDist") - d;
    this.failsafe &= ~FS.GEOFENCE;
    if (!this.canRth() || !this.armed || !this.inAir || d < 1) { this.atFence = false; return; }
    if (this.auto === AutoAction.NONE && this.mode !== FlightMode.POS_HOLD && (this.vN * this.posN + this.vE * this.posE) / d > fenceSpeed(room)) {
      this.mode = FlightMode.POS_HOLD;
      this.event(EventLevel.INFO, EventCode.MODE_CHANGED, "Mode changed", this.mode);
    }
    const was = this.atFence;
    this.atFence = room < (was ? 4 : 1);
    if (this.atFence) this.failsafe |= FS.GEOFENCE;
    if (!this.atFence || was) return;
    this.event(EventLevel.WARN, EventCode.GEOFENCE_BREACH, "Geofence reached", 2);
    const a = this.p("gfAction");
    if (!a || this.auto !== AutoAction.NONE) return;
    this.auto = a === 2 ? AutoAction.RTH : AutoAction.HOLD;
    this.sticksWait = true;
  }

  // ---- flight state ----
  private t = 0;
  private armed = false;
  private mode: number = FlightMode.POS_HOLD;
  private auto: number = AutoAction.NONE;
  private failsafe = 0;
  private inAir = false;
  private landedT = 0;
  private flightTime = 0;
  private posN = 0;
  private posE = 0;
  private alt = 0;
  private vN = 0;
  private vE = 0;
  private vz = 0;
  private heading = 274;
  private roll = 0;
  private pitch = 0; // FLU: + = nose down
  private homeSet = false;
  /** wall clock from SET_TIME: UTC ms at uptime atMs */
  private wallclock: { unixMs: number; atMs: number; tzMin: number } | null = null;
  private killedFall = false;

  // ---- power ----
  private usedMah = 0;
  private current = 0;
  private scaleV = 110.0;
  private scaleI = 1.0;
  private lastFlightScaleI = 1.0; // scaleI the last flight's mAh were counted with (as the firmware stores it)
  private lastFlightMah = 1240;   // mAh of the last flight (> 20 mAh), 0 = none recorded
  private mahAtArm = 0;
  private battLevel = 0;          // BattWarn latched as in the firmware (left only when disarmed)
  private battLock = false;       // EMERGENCY: landing locked, only KILL overrides

  // ---- inputs ----
  private rc = { throttle: -1000, yaw: 0, pitch: 0, roll: 0 };
  private appTime = new AppTime();
  private lastAppMsg = 0; // s, last RC or heartbeat
  private rcT = -1e9;      // s, last RC frame (RC older than 0.25 s is stale, HANDOVER §6)
  private appInput = false;
  private elrsLinked: boolean;
  private elrsActive = false; // radio sticks moved → radio overrides the app

  // ---- params, calibration, motors ----
  private params = new Map<number, number>();
  private saved = new Map<number, number>();
  private cal: Cal | null = null;
  private compassCalibrated = false;
  /** the siren of FIND plays until then */
  findUntil = 0;
  private motorTest: { motor: number; until: number; pct: number } | null = null;
  private readonly motorRev = 0;   // never reversed in software (MOTOR_REVERSE refused)
  private motorOk = 0;

  // ---- output ----
  private out: Uint8Array[] = [];
  private acc: Record<string, number> = {};
  private seq = 0;
  private decim = 4;
  private ackCache = new Map<string, Uint8Array>();
  private rates = { flight: 10, power: 5, nav: 5, motors: 5, system: 2, checks: 2, caps: 0.2, status: 10, state: 60 };

  // ---- battery monitor (firmware 0.5.0): set to simulate a stopped BattTask (EVENT 33) ----
  battMonitorLost = false;
  private battMonitorLostSent = false;

  // ---- flight log (firmware 0.5.0, HANDOVER_APP.md §4-§5) ----
  private logs: SimLog[] = [];
  private logOpen: SimLog | null = null;
  private logNextId = 1;
  private logSerial = 1;
  private logCmdT = -1e9;
  private disarmT = -1e9;
  private preEvents: { t: number; level: number; code: number; arg: number }[] = [];
  private logRd: { port: LogPortKind; seq: number; id: number; off: number; end: number } | null = null;
  private logErase: { seq: number; until: number } | null = null;
  private logPending = new Set<string>();
  private logAcks = new Map<string, Uint8Array>();
  private usbOut: Uint8Array[] = [];
  /** LOG_DATA frames (240 B) per 20 ms tick: BLE ≈ 24 kB/s, USB ≈ 480 kB/s */
  logFramesPerTick: Record<LogPortKind, number> = { ble: 2, usb: 40 };
  /** wall-clock ms of the last tick: the USB simulator ticks the drone only when no BLE simulator does */
  lastTickAt = 0;
  /** the drone was powered on this long before the simulation started */
  private readonly bootS = 42;

  constructor(model: SimModel) {
    this.model = model;
    this.outdoor = model === "outdoor";
    this.name = this.outdoor ? "ACwing #1" : "ACwing Indoor";
    this.cells = 4;
    this.sensors = SENSOR.IMU | SENSOR.BARO | SENSOR.MAG_FC | SENSOR.FLOW | SENSOR.TOF | SENSOR.CURRENT | SENSOR.ELRS | SENSOR.LEDS | SENSOR.FLASH_LOG;
    if (this.outdoor) this.sensors |= SENSOR.GNSS | SENSOR.MAG_GPS | SENSOR.ESC_TLM;
    this.elrsLinked = this.outdoor;
    PARAMS.forEach((p) => {
      this.params.set(p.id, p.def);
      this.saved.set(p.id, p.def);
    });
    this.chooseFrame(Frame.B1);
    this.params.forEach((v, k) => this.saved.set(k, v));
    this.homeSet = this.outdoor;
    // two flights already in the log flash
    this.logs.push(this.syntheticLog(25, 1.0), this.syntheticLog(48, 1.4));
  }

  private layoutParams() { return ["motorLayout", ...OUT_KEYS].map((k) => Math.round(this.p(k))); }
  /** ml_state() of the firmware: 0, -1 not possible, -2 changed after the start */
  private layoutState() {
    if (this.layoutParams().some((v, i) => v !== this.layout[i])) return -2;
    return mapOk(this.nMotors, this.layout.slice(1)) ? 0 : -1;
  }

  /** a profile writes its values in the parameters; returns the ids it changed */
  private chooseFrame(frame: number) {
    const values = Object.entries(FRAME_VALUES[frame] ?? {}).map(([key, v]) => [PARAM_BY_KEY[key].id, v] as const);
    this.params.set(PARAM_BY_KEY.frame.id, frame);
    values.forEach(([id, v]) => this.params.set(id, v));
    return values.map(([id]) => id);
  }

  /** Called when a client subscribes: CAPS + INIT immediately, as the firmware does. */
  onSubscribe() {
    if (!this.armed) this.layout = this.layoutParams();      // a new link: here the drone has been restarted
    this.appTime = new AppTime(); // maybe another phone
    this.ackCache.clear();       // as the firmware: a new session starts without the answers of the old one
    this.emitCaps();
    this.emit(FT.INIT, new Uint8Array(137));
  }

  /** Frames produced since the last call. */
  drain(): Uint8Array[] {
    const o = this.out;
    this.out = [];
    return o;
  }

  /** a program has the USB port open: every frame goes there too, CAPS first (app_task.c) */
  private usbOpen = false;
  usbSession(open: boolean) {
    this.usbOpen = open;
    this.usbOut = [];
    this.usbAcks.clear();
    if (open) this.emitCaps();
  }

  private emit(type: number, payload: Uint8Array) {
    const f = encodeFrame(type, payload);
    this.out.push(f);
    if (this.usbOpen) this.usbOut.push(f);
  }

  private event(level: number, code: number, text: string, arg = 0) {
    this.emit(FT.EVENT, M.encodeEvent({ level, code, arg, text }));
    const t = this.uptimeMs();
    if (this.logOpen) this.logOpen.w.record(LR.EVENT, { t_ms: t, level, code, arg });
    else this.preEvents = [...this.preEvents.filter((e) => t - e.t < 2000), { t, level, code, arg }].slice(-8);
  }

  private uptimeMs() {
    return Math.round((this.t + this.bootS) * 1000);
  }

  private p(key: string) {
    const def = PARAMS.find((x) => x.key === key)!;
    return this.params.get(def.id) ?? def.def;
  }

  /* ================================================================ */
  /* Commands                                                          */
  /* ================================================================ */

  command(bytes: Uint8Array) {
    if (this.firmware.off) return;
    if (bytes[0] === OP.FW_DATA) return this.firmware.block("ble", bytes);
    const c = parseCommand(bytes);
    if (!c) return;
    if (c.op === OP.SEND_INIT) return this.emit(FT.INIT, new Uint8Array(137));
    if (c.op === OP.STATE_DECIM && "n" in c) {
      this.decim = c.n;
      return;
    }
    if (!("seq" in c)) return;
    const { op, seq, r } = c;
    // held on the way: moved back by its delay, dropped above 0.25 s (firmware 0.26.0, HANDOVER §6)
    const late = op === OP.RC || op === OP.HEARTBEAT ? this.appTime.late(seq, this.t * 1000, !this.armed) : 0;
    if (late > APP_OLD_MS) return;
    const sent = Math.max(this.lastAppMsg, this.t - late / 1000);
    if (op === OP.RC) {
      this.rc = { throttle: r.i16(), yaw: r.i16(), pitch: r.i16(), roll: r.i16() };
      this.lastAppMsg = sent;
      this.rcT = this.t - late / 1000;
      this.appInput = true;
      return;
    }
    if (op === OP.HEARTBEAT) {
      this.lastAppMsg = sent;
      return;
    }
    if (op === OP.LOG_LIST || op === OP.LOG_READ || op === OP.LOG_ERASE) return this.logCommand("ble", op, seq, r);
    // A repeated sequence number gets the same ACK again and is NOT executed twice.
    const key = `${op}:${seq}`;
    const cached = this.ackCache.get(key);
    if (cached) return this.out.push(cached);
    const [result, reason] = isFwOp(op) ? this.firmware.command("ble", op, r, this.armed, this.t) : this.firmware.blocks(op) ? [AckResult.REJECTED, Reason.FW_UPDATE] : this.exec(op, r);
    const ack = encodeFrame(FT.ACK, M.encodeAck({ op, seq, result, reason }));
    this.ackCache.set(key, ack);
    if (this.ackCache.size > 64) this.ackCache.delete(this.ackCache.keys().next().value!);
    this.out.push(ack);
  }

  private areaIndoor = false;
  /** indoor rules (firmware control/indoor_rules.c): the present setting on the ground, the one of the arming while armed */
  private indoor() {
    return this.armed ? this.areaIndoor : indoorRules(this.p("flightArea"), this.sensors);
  }
  /** maxTilt, maxYawRate: lower in a room */
  private stickMax(key: keyof typeof ROOM_LIMIT) {
    return this.indoor() ? Math.min(this.p(key), ROOM_LIMIT[key]) : this.p(key);
  }
  /** the speed at full stick: beginner halves the parameter, then the cap of the room (fc_core.c) */
  private hSpeed(beginner: number) {
    const v = this.p("maxHSpeed") * beginner;
    return this.indoor() ? Math.min(v, ROOM_LIMIT.maxHSpeed) : v;
  }
  /** top of the allowed space: gfMaxAlt, and with the indoor rules gfCeiling too if a ToF sees the floor (ceiling_h_kind()) */
  private ceiling() {
    const max = this.p("gfMaxAlt"), top = this.p("gfCeiling");
    const room = this.indoor() && !!(this.sensors & SENSOR.TOF) && top < max;
    return { m: room ? top : max, room };
  }

  /** the checks of ARM, 0 = may arm */
  private armRefusal(): number {
    if (this.armed) return Reason.ARMED;
    if (this.calRunning()) return Reason.CALIBRATING;
    if (this.inAir) return Reason.NOT_LANDED;
    // throttle "low": bottom of the stick in ACRO/ANGLE, not above centre in the hold modes (centre = hold altitude)
    const holdMode = this.mode === FlightMode.ALT_HOLD || this.mode === FlightMode.POS_HOLD;
    if (this.appInput && this.t - this.rcT < 0.5 && this.rc.throttle > (holdMode ? 100 : -900)) return Reason.THROTTLE_NOT_LOW;
    if (this.battLevel >= BattWarn.CRITICAL || this.battMonitorLost) return Reason.BATTERY_LOW;
    if (!frameReady(this.p("frame"), this.p("battCells"))) return Reason.NO_FRAME;
    if (this.layoutState()) return Reason.MOTOR_LAYOUT;
    if (this.indoor() && !(this.sensors & SENSOR.TOF)) return Reason.NO_TOF;
    if (this.indoor() && this.mode === FlightMode.ACRO) return Reason.INDOOR;
    if (this.p("armRequireChecks") && !this.checks().ready) return Reason.CHECKS_FAILING;
    return 0;
  }

  private armNow() {
    this.findUntil = 0;
    this.areaIndoor = this.indoor();     // the rules of the arming stay until the disarm
    this.armed = true;
    this.mahAtArm = this.usedMah;
    this.landedT = 0;
    this.flightTime = 0;                 // fc_arm.c fci_arm_now(): fc.flight_ms = 0, not taken off yet
    if (this.outdoor && !this.homeSet) this.homeSet = true;
    this.event(EventLevel.INFO, EventCode.ARMED, "Armed");
  }

  /* ---- guided mode (ADR 0033) ---- */
  private guided = new SimGuided();
  private here() { return { n: this.posN, e: this.posE, alt: this.alt, heading: this.heading, vN: this.vN, vE: this.vE }; }
  private sticksMoved() { return Math.max(Math.abs(this.rc.throttle), Math.abs(this.rc.yaw), Math.abs(this.rc.pitch), Math.abs(this.rc.roll)) > 300; }
  private guidedRefusal(): number {
    if (!this.armed || !this.inAir) return Reason.NOT_ARMED;
    if (this.elrsActive) return Reason.RADIO_OVERRIDE;
    if (this.battLevel >= BattWarn.CRITICAL || this.battMonitorLost) return Reason.BATTERY_LOW;
    if (!this.gpsNav() && !(this.sensors & SENSOR.FLOW)) return Reason.SENSOR_MISSING;
    return this.t - this.rcT > 0.25 || this.sticksMoved() ? Reason.STICKS : 0;
  }
  /** why: PV2_GUIDED_* */
  private guidedOver(why: number, next: number) {
    const g = this.guided;
    g.on = false;
    this.auto = next;
    this.event(why === 1 || (why === 3 && !g.id) ? EventLevel.INFO : EventLevel.WARN, EventCode.GUIDED_ENDED, "Guided mode ended", (why << 8) | g.id);
    g.id = 0;
  }

  /* ---- tuning stand (ADR 0030): control/stand.c without the physics. The results are those of a Mech B1, a little different each time ---- */
  private standT = 0; private standAxis = 0; private standThr = 0; private standRuns = 0;
  private standAbort(reason: number) {
    const phase = this.standT < 3 ? 1 : this.standT < 5 ? 2 : this.standT < 8 ? 3 : 4;
    this.event(EventLevel.WARN, EventCode.STAND_ABORTED, "Stand test stopped", (phase << 8) | reason);
    this.disarm(DisarmCause.STAND);
  }
  private stepStand(dt: number) {
    this.standT += dt;
    const fresh = this.appInput && this.t - this.rcT < 0.25;
    if (this.elrsActive || this.t - this.lastAppMsg > 0.5) return this.standAbort(5);
    if (fresh && (Math.max(Math.abs(this.rc.yaw), Math.abs(this.rc.pitch), Math.abs(this.rc.roll)) > 300 || Math.abs(this.rc.throttle - this.standThr) > 300)) return this.standAbort(4);
    if (this.battLevel >= BattWarn.CRITICAL) return this.standAbort(8);
    if (this.standT < 14.3) return;
    this.disarm(DisarmCause.STAND);
    const k = [0, 31, -24][this.standRuns++ % 3], gain = (this.standAxis ? 1651 : 1674) + k;
    this.event(EventLevel.INFO, EventCode.STAND_GAIN, `${this.standAxis ? "Pitch" : "Roll"} ${gain} rad/s2, fit error 3.5 %`, (this.standAxis << 24) | (35 << 16) | gain);
    this.event(EventLevel.INFO, EventCode.STAND_LAG, "Motor lag 30.00 ms, delay 4.00 ms", (3000 << 16) | 400);
  }

  private exec(op: number, r: Reader): [number, number] {
    const ok: [number, number] = [AckResult.OK, Reason.NONE];
    const rej = (why: number): [number, number] => [AckResult.REJECTED, why];
    // battery EMERGENCY (firmware 0.5.0): the landing cannot be changed, only KILL
    if (this.battLock && (op === OP.SET_MODE || op === OP.HOLD || op === OP.RTH || op === OP.TAKEOFF)) return rej(Reason.BATTERY_LOW);
    if (this.landLocked && this.auto === AutoAction.LAND && (op === OP.HOLD || op === OP.RTH)) return rej(Reason.NONE);
    if (this.auto === AutoAction.STAND && (op === OP.LAND || op === OP.HOLD || op === OP.RTH || op === OP.TAKEOFF || op === OP.SET_MODE)) {
      this.standAbort(6);
      return op === OP.LAND || op === OP.HOLD ? ok : rej(Reason.NONE);
    }
    switch (op) {
      case OP.ARM: {
        if (r.u8_() !== ARM_MAGIC[0] || r.u8_() !== ARM_MAGIC[1]) return [AckResult.INVALID, Reason.NONE];
        const why = this.armRefusal();
        if (why) return rej(why);
        this.armNow();
        return ok;
      }
      case OP.STAND: {
        if (r.u8_() !== ARM_MAGIC[0] || r.u8_() !== ARM_MAGIC[1]) return [AckResult.INVALID, Reason.NONE];
        const axis = r.u8_();
        if (axis > 1) return [AckResult.INVALID, Reason.NONE];
        const why = this.armRefusal();
        if (why) return rej(why);
        this.armNow();
        this.auto = AutoAction.STAND;
        this.standT = 0; this.standAxis = axis; this.standThr = this.rc.throttle;
        return ok;
      }
      case OP.GUIDED: {
        const on = r.u8_(), radius = r.u8_();
        if (on > 1) return [AckResult.INVALID, Reason.NONE];
        if (!on) { if (this.guided.on) this.guidedOver(1, AutoAction.HOLD); return ok; }
        if (this.guided.on) return ok;
        const why = this.guidedRefusal();
        if (why || (this.auto !== AutoAction.NONE && this.auto !== AutoAction.HOLD)) return rej(why);
        this.guided.start(this.here(), radius);
        this.auto = AutoAction.GUIDED;
        this.mode = FlightMode.POS_HOLD;
        return ok;
      }
      case OP.MOVE: {
        const id = r.u8_(), m = { fwd: r.i16() / 100, left: r.i16() / 100, up: r.i16() / 100, turn: r.i16() / 10, v: r.u16() / 100 };
        if (!id) return [AckResult.INVALID, Reason.NONE];
        if (!this.guided.on) return rej(Reason.NONE);
        if (id === this.guided.last) { if (!this.guided.id) this.event(EventLevel.INFO, EventCode.GUIDED_DONE, "Move done", id); return ok; }
        if (this.guided.id) return [AckResult.BUSY, Reason.NONE];
        if (Math.abs(m.turn) > 720) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        return this.guided.order(id, m, this.ceiling().m) ? ok : rej(Reason.OUT_OF_RANGE);
      }
      case OP.VELOCITY: {
        const v = { fwd: r.i16() / 100, left: r.i16() / 100, up: r.i16() / 100, turn: r.i16() / 10 };
        if (!this.guided.on) return rej(Reason.NONE);
        if (this.guided.id) return [AckResult.BUSY, Reason.NONE];
        this.guided.drive(v);
        return ok;
      }
      case OP.FLIP: {
        // autonomous flip (ADR 0012): the gate of the firmware, simplified (no T/W model: a low battery refuses)
        const axis = r.u8_();
        if (axis > 3) return [AckResult.INVALID, Reason.NONE];
        if (this.indoor()) return rej(Reason.INDOOR);
        if (!this.armed || !this.inAir) return rej(Reason.NOT_ARMED);
        if (this.auto !== AutoAction.NONE || this.failsafe || this.p("beginner") || this.mode === FlightMode.ACRO) return rej(Reason.NONE);
        if (this.alt < this.p("flipMinH")) return rej(Reason.OUT_OF_RANGE);
        if (this.battLevel >= BattWarn.LOW) return rej(Reason.THRUST_LOW);
        this.auto = AutoAction.FLIP;
        this.flipT = 0; this.flipAxis = axis;
        return ok;
      }
      case OP.LAUNCH: {
        // hand launch (ADR 0011): the ARM checks, the beginner rule, then armed with the motors stopped
        if (r.u8_() !== ARM_MAGIC[0] || r.u8_() !== ARM_MAGIC[1]) return [AckResult.INVALID, Reason.NONE];
        if (this.indoor()) return rej(Reason.INDOOR);
        if (this.armed) return rej(Reason.ARMED);
        if (this.calRunning()) return rej(Reason.CALIBRATING);
        if (this.inAir) return rej(Reason.NOT_LANDED);
        if (this.p("beginner")) return rej(Reason.NONE);
        if (this.battLevel >= BattWarn.CRITICAL || this.battMonitorLost) return rej(Reason.BATTERY_LOW);
        if (this.battLevel >= BattWarn.LOW) return rej(Reason.THRUST_LOW);
        if (this.p("armRequireChecks") && !this.checks().ready) return rej(Reason.CHECKS_FAILING);
        this.areaIndoor = false;             // refused above otherwise
        this.armed = true;
        this.mahAtArm = this.usedMah;
        this.landedT = 0;
        this.flightTime = 0;                 // fc_arm.c fci_arm_now(): fc.flight_ms = 0, not taken off yet
        this.auto = AutoAction.LAUNCH;
        this.launchT = 0;
        this.event(EventLevel.INFO, EventCode.ARMED, "Armed");
        this.event(EventLevel.INFO, EventCode.LAUNCH_READY, "Launch ready: toss the drone up");
        return ok;
      }
      case OP.DISARM:
        if (!this.armed) return ok;
        if (this.inAir) return rej(Reason.NOT_LANDED);
        this.disarm();
        return ok;
      case OP.TAKEOFF: {
        const alt = r.u16() / 100 || this.p("takeoffAlt");
        if (!this.armed) return rej(Reason.NOT_ARMED);
        if (this.inAir) return rej(Reason.NOT_LANDED);
        this.auto = AutoAction.TAKEOFF;
        this.landLocked = false;
        this.takeoffTarget = clamp(alt, 0.5, 3);
        this.inAir = true;
        this.event(EventLevel.INFO, EventCode.TAKEOFF_STARTED, "Takeoff");
        return ok;
      }
      case OP.LAND:
        if (!this.armed || !this.inAir) return rej(Reason.NOT_ARMED);
        this.auto = AutoAction.LAND;
        if (this.keepsLand()) this.landLocked = true;
        return ok;
      case OP.RTH:
        if (!this.canRth()) return rej(Reason.NO_GPS);
        if (!this.armed || !this.inAir) return rej(Reason.NOT_ARMED);
        this.auto = AutoAction.RTH;
        return ok;
      case OP.HOLD:
        this.auto = this.inAir ? AutoAction.HOLD : AutoAction.NONE;
        return ok;
      case OP.KILL: {
        const m = [r.u8_(), r.u8_(), r.u8_(), r.u8_()];
        if (m.some((v, i) => v !== KILL_MAGIC[i])) return [AckResult.INVALID, Reason.NONE];
        if (this.inAir) this.killedFall = true;
        this.findUntil = 0;
        this.disarm(DisarmCause.KILL);
        this.event(EventLevel.CRITICAL, EventCode.MOTOR_KILLED, "Motors stopped");
        return ok;
      }
      case OP.SET_MODE: {
        // firmware 0.50.5: not while a launch waits in the hand, nor in a flip
        if (this.auto === AutoAction.LAUNCH || this.auto === AutoAction.FLIP) return rej(Reason.NONE);
        const m = r.u8_();
        if (m > FlightMode.POS_HOLD) return [AckResult.INVALID, Reason.NONE];
        if (m === FlightMode.POS_HOLD && !(this.sensors & (SENSOR.GNSS | SENSOR.FLOW))) return rej(Reason.SENSOR_MISSING);
        if (m === FlightMode.ACRO && this.p("beginner")) return rej(Reason.NONE);
        if (m === FlightMode.ACRO && this.indoor()) return rej(Reason.INDOOR);
        this.mode = m;
        this.landLocked = false;
        // it ends an automatic action, also one kept by a failsafe (fc_core.c)
        if (this.auto !== AutoAction.NONE && this.auto !== AutoAction.TAKEOFF) { this.auto = AutoAction.NONE; this.fsLong = false; }
        this.event(EventLevel.INFO, EventCode.MODE_CHANGED, `Mode ${m}`, m);
        return ok;
      }
      case OP.PARAM_GET: {
        const id = r.u16();
        if (!PARAM_BY_ID[id]) return [AckResult.INVALID, Reason.UNKNOWN_PARAM];
        this.emitParam(id);
        return ok;
      }
      case OP.PARAM_SET: {
        const id = r.u16(), v = r.f32();
        const d = PARAM_BY_ID[id];
        if (!d) return [AckResult.INVALID, Reason.UNKNOWN_PARAM];
        if (!(v >= d.min - 1e-6 && v <= d.max + 1e-6)) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        if (/^(frame|motorLayout|motorOut\d)$/.test(d.key) && this.armed) return rej(Reason.ARMED);
        this.params.set(id, v);
        this.emitParam(id);
        if (d.key === "frame") this.chooseFrame(v).forEach((k) => this.emitParam(k));
        return ok;
      }
      case OP.PARAM_SAVE:
        this.params.forEach((v, k) => this.saved.set(k, v));
        this.event(EventLevel.INFO, EventCode.PARAMS_SAVED, "Settings saved");
        PARAMS.forEach((p) => this.emitParam(p.id));
        return ok;
      case OP.PARAM_DEFAULTS:
        if (this.armed) return rej(Reason.ARMED);
        PARAMS.forEach((p) => this.params.set(p.id, p.def));
        PARAMS.forEach((p) => this.emitParam(p.id));
        return ok;
      case OP.PARAM_LIST:
        PARAMS.forEach((p) => this.emitParam(p.id));
        return ok;
      case OP.CAL_START:
        return this.calStart(r.u8_(), r.u8_());
      case OP.CAL_CAPTURE:
        return this.calCapture();
      case OP.CAL_ABORT:
        if (!this.cal) return rej(Reason.NOT_CALIBRATING);
        this.cal = null;
        this.motorTest = null;
        return ok;
      case OP.CAL_SAVE:
        if (!this.cal || this.cal.state !== CalState.DONE && this.cal.type !== CalType.MOTORS) return rej(Reason.NOT_CALIBRATING);
        if (this.cal.type === CalType.COMPASS) this.compassCalibrated = true;
        this.cal.state = CalState.SAVED;
        this.emitCal();
        this.event(EventLevel.INFO, EventCode.CALIB_DONE, "Calibration saved", this.cal.type);
        this.cal = null;
        return ok;
      case OP.CAL_RESTORE:
        if (this.armed) return rej(Reason.ARMED);
        return ok;
      case OP.CAL_SET_REF: {
        const type = r.u8_(), idx = r.u8_(), v = r.f32();
        return this.calSetRef(type, idx, v);
      }
      case OP.FIND: {
        // control/fc_tones.c: an order, motorTones does not matter
        const s = r.u8_();
        if (s > 120) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        if (s && this.armed) return rej(Reason.ARMED);
        if (s && this.calRunning()) return rej(Reason.CALIBRATING);
        this.findUntil = this.t + s;
        return ok;
      }
      case OP.MOTOR_TEST: {
        const motor = r.u8_(), pct = r.u8_(), dur = r.u16(), magic = r.u8_();
        if (magic !== PROPS_OFF_MAGIC) return rej(Reason.PROPS_CONFIRM_MISSING);
        if (this.armed) return rej(Reason.ARMED);
        if (this.layoutState()) return rej(Reason.MOTOR_LAYOUT);
        if (motor < 1 || motor > this.nMotors || pct > 20) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        this.motorTest = { motor, until: this.t + Math.min(dur, 3000) / 1000, pct };
        this.motorOk |= 1 << (motor - 1);
        return ok;
      }
      case OP.MOTOR_REVERSE: {
        const m = r.u8_();
        if (this.armed) return rej(Reason.ARMED);
        if (m < 1 || m > this.nMotors) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        return rej(Reason.FIXED_DIRECTION);   // as the firmware (cal_motors.h)
      }
      case OP.MOTOR_REMAP:
        return this.armed ? rej(Reason.ARMED) : ok;
      case OP.STREAM_RATES:
        this.rates.flight = clamp(r.u8_(), 1, 20);
        this.rates.power = clamp(r.u8_(), 1, 10);
        this.rates.nav = clamp(r.u8_(), 1, 10);
        this.rates.motors = clamp(r.u8_(), 1, 10);
        this.rates.system = clamp(r.u8_(), 1, 5);
        return ok;
      case OP.REQUEST: {
        const ft = r.u8_();
        if (ft === FT.CAPS) this.emitCaps();
        else if (ft === FT.CHECKS) this.emit(FT.CHECKS, M.encodeChecks(this.checks()));
        else if (ft === FT.INIT) this.emit(FT.INIT, new Uint8Array(137));
        else return [AckResult.UNSUPPORTED, Reason.NONE];
        return ok;
      }
      case OP.SET_NAME:
        this.name = r.str(16) || this.name;
        this.emitCaps();
        return ok;
      case OP.SET_TIME: {
        const unixS = r.u32(), ms = r.u16(), tz = r.i16();
        if (unixS < 1704067200 || ms > 999 || tz < -840 || tz > 840) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
        this.wallclock = { unixMs: unixS * 1000 + ms, atMs: this.uptimeMs(), tzMin: tz };
        if (this.logOpen) this.logTime(this.logOpen.w);
        return ok;
      }
      default:
        return [AckResult.UNSUPPORTED, Reason.NONE];
    }
  }

  private takeoffTarget = 1;
  private launchT = 0; // s in the hand since LAUNCH (the simulator tosses the drone after 3 s)
  private flipT = 0; // s since FLIP
  private flipAxis = 0;
  private fsLong = false;
  /** Firmware 0.20.0 (control/land_lock.c, F1 and F8), indoors: 1 s of silence is a LAND whatever fsAppShort and fsAppLong
   *  say, and that LAND or one of the app ends only with SET_MODE, TAKEOFF or KILL. null: as the version in `fw`;
   *  true / false: tests, with or without the rule. */
  landKept: boolean | null = null;
  /** the version in CAPS; tests set an older one, without that rule */
  fw: [number, number, number] = [0, 59, 0];
  private noSticks = new NoSticks();
  /** firmware update (simFirmware.ts) */
  readonly firmware = new SimFirmware((link, m) => this.logOut(link, FT.FW, M.encodeFw(m)));
  private landLocked = false;
  /** firmware 0.22.0: a failsafe hover ends after fsHoverTime and never replaces a landing (control/hover_timeout.c) */
  private hoverEnds() { return fwAtLeast(this.fw, [0, 22, 0]); }
  private keepsLand() { return this.landKept ?? (landsAloneIndoors(this.fw) && this.indoor()); }
  private collectiveThr = 0; // ACRO / ANGLE: collective 0..1 from the throttle stick
  private gfCeilEv = false;  // EVENT 23 sent for the current ceiling breach
  private holdThr = 0;       // throttle stick when HOLD began (cancel reference)
  private holdPrev = false;
  private landIdle = false;  // touched down: idle until disarm or stick at the bottom

  /**
   * ACRO / ANGLE, no automatic action: thrust from the throttle stick (as the firmware,
   * thrust = (stick + 1) / 2, centre = hover), attitude from the sticks (ANGLE: angle up to maxTilt;
   * ACRO: rate, 4 × maxYawRate as fc_core.c), yaw rate; the motion follows thrust, gravity and drag.
   */
  private stepCollective(dt: number, thr: number, yawIn: number, pIn: number, rIn: number, beginner: number) {
    const g = 9.81;
    // bottom 0, centre = hover, top 1 (fc_ref.c collective(); the simulated hover is HOVER_THR)
    this.collectiveThr = this.landIdle && !this.inAir ? 0 : thr <= 0 ? (thr + 1) * HOVER_THR : HOVER_THR + thr * (1 - HOVER_THR);
    if (this.inAir) {
      if (this.mode === FlightMode.ANGLE) {
        const tilt = this.stickMax("maxTilt") * beginner;
        this.pitch = approach(this.pitch, pIn * tilt, 8, dt);
        this.roll = approach(this.roll, rIn * tilt, 8, dt);
      } else {
        const rate = 4 * this.stickMax("maxYawRate") * beginner;
        this.pitch = wrap180(this.pitch + pIn * rate * dt);
        this.roll = wrap180(this.roll + rIn * rate * dt);
      }
      this.heading = wrap360(this.heading + yawIn * this.stickMax("maxYawRate") * beginner * dt);
    } else {
      this.pitch = approach(this.pitch, 0, 10, dt);
      this.roll = approach(this.roll, 0, 10, dt);
    }
    // thrust along the body z axis (FLU, pitch + = nose down, roll + = right wing down)
    const a = g * this.collectiveThr / HOVER_THR;
    const th = this.pitch * D2R, ph = this.roll * D2R, h = this.heading * D2R;
    const aF = a * Math.sin(th) * Math.cos(ph), aR = a * Math.sin(ph), aU = a * Math.cos(th) * Math.cos(ph);
    const windN = 0.4, kH = 0.5, kV = 0.8;   // light wind from the south, linear drag
    const aN = aF * Math.cos(h) - aR * Math.sin(h) - kH * (this.vN - windN);
    const aE = aF * Math.sin(h) + aR * Math.cos(h) - kH * this.vE;
    const aZ = aU - g - kV * this.vz;
    if (!this.inAir) {
      // on the ground: lift-off once the thrust beats gravity (as fc_core.c detects it from the height)
      this.vN = this.vE = this.vz = 0;
      if (aZ > 0.2) this.inAir = true;
      else return;
    }
    this.vN += aN * dt;
    this.vE += aE * dt;
    this.vz += aZ * dt;
    const { m: ceiling, room } = this.ceiling();
    if (this.alt >= ceiling && this.vz > 0) {
      this.vz = 0;                         // no climb above the ceiling (gfMaxAlt / gfCeiling)
      if (!this.gfCeilEv) this.event(EventLevel.WARN, EventCode.GEOFENCE_BREACH, "Geofence reached", room ? 1 : 0);
      this.gfCeilEv = true;
    } else if (this.alt < ceiling - 0.2) this.gfCeilEv = false;
    this.posN += this.vN * dt;
    this.posE += this.vE * dt;
    this.alt = Math.max(0, this.alt + this.vz * dt);
    if (this.alt <= 0) {
      this.vN *= 0.5; this.vE *= 0.5;      // ground friction on a touchdown
      if (this.vz < 0) this.vz = 0;
    }
  }

  /** control/flight_rec.c, without the radio, flow and launch reasons */
  private rec = { longestMs: 0, gaps: 0, reason: 0, bridgeResets: 0 };
  private recGap = false;
  private recLanding = false;
  private stepRecord(silent: number) {
    if (!this.armed) { this.rec = { longestMs: 0, gaps: 0, reason: 0, bridgeResets: 0 }; this.recGap = this.recLanding = false; return; }
    const ms = this.elrsActive ? 0 : silent * 1000, gap = ms > 250;
    this.rec.longestMs = Math.max(this.rec.longestMs, ms);
    if (gap && !this.recGap) this.rec.gaps++;
    this.recGap = gap;
    const landing = this.auto === AutoAction.LAND || this.auto === AutoAction.RTH;
    if (landing && !this.recLanding) this.rec.reason = this.failsafe & FS.BATTERY ? 5 : ms > 1000 ? 3 : 2;
    this.recLanding = landing;
  }

  private disarm(cause: DisarmCause = DisarmCause.COMMAND) {
    this.armed = false;
    this.landIdle = false;
    if (this.usedMah - this.mahAtArm > 20) {
      this.lastFlightMah = Math.round(this.usedMah - this.mahAtArm);
      this.lastFlightScaleI = this.scaleI;
    }
    this.event(EventLevel.INFO, EventCode.FLIGHT_RECORD, "Flight record", packFlightRecord(this.rec));
    this.disarmT = this.t;
    this.auto = AutoAction.NONE;
    this.failsafe = 0;
    this.battLock = false;
    this.landLocked = false;
    this.event(EventLevel.INFO, EventCode.DISARMED, "Disarmed", cause);
  }

  /* ================================================================ */
  /* Calibration                                                       */
  /* ================================================================ */

  /** as calib_mgr.c cal_running(): DONE and FAILED are finished (FAILED put the values back), they block nothing */
  private calRunning() {
    return !!this.cal && this.cal.state !== CalState.DONE && this.cal.state !== CalState.FAILED;
  }

  private calStart(type: number, option: number): [number, number] {
    if (this.armed) return [AckResult.REJECTED, Reason.ARMED];
    if (this.calRunning()) return [AckResult.BUSY, Reason.CALIBRATING];
    const base = { type, state: CalState.RUNNING, step: 1, progress: 0, quality: 0xff, reason: 0, t: 0 };
    switch (type) {
      case CalType.ACCEL:
        this.cal = { ...base, state: CalState.WAITING_USER, data: { kind: "accel", doneMask: 0, current: 0, stillPct: 0, offsetMg: [0, 0, 0], scale: [1, 1, 1], fitErrPct: 0 } };
        break;
      case CalType.LEVEL:
        this.cal = { ...base, data: { kind: "level", rollDeg: -0.3, pitchDeg: 0.5, remainingMs: 5000, trimRollDeg: 0, trimPitchDeg: 0 } };
        break;
      case CalType.GYRO:
        this.cal = { ...base, data: { kind: "gyro", remainingMs: 5000, biasDps: [0, 0, 0], noiseDps: 0, tempC: 31.2 } };
        break;
      case CalType.COMPASS:
        this.cal = { ...base, step: 2, data: {
          kind: "compass", coverage: Array(36).fill(false), interfFc: 18,
          interfGps: this.sensors & SENSOR.MAG_GPS ? 6 : null, qualityFc: null, qualityGps: null,
        } };
        this.calOption = option;
        break;
      case CalType.FLOW_TOF:
        if (!(this.sensors & SENSOR.FLOW)) return [AckResult.REJECTED, Reason.SENSOR_MISSING];
        this.cal = { ...base, state: CalState.WAITING_USER, data: { kind: "flow", tofMm: 12, heightMm: 0, flowQ: 0, matchPct: 0, axesDone: 0, scaleX: 1, scaleY: 1, tofOffMm: 0 } };
        break;
      case CalType.BATTERY:
        this.cal = { ...base, state: CalState.WAITING_USER, data: { kind: "battery", vbatV: this.vbat(), scaleV: this.scaleV, scaleI: this.scaleI, usedMah: this.lastFlightMah } };
        break;
      case CalType.MOTORS:
        this.cal = { ...base, state: CalState.WAITING_USER, data: { kind: "motors", motor: 0, spinning: false, revMask: this.motorRev, okMask: 0 } };
        this.motorOk = 0;
        break;
      case CalType.STICKS:
        if (!this.elrsLinked) return [AckResult.REJECTED, Reason.SENSOR_MISSING];
        this.cal = { ...base, state: CalState.WAITING_USER, data: { kind: "sticks", centre: [988, 1501, 1498, 1502], min: [1500, 1500, 1500, 1500], max: [1500, 1500, 1500, 1500], auxPos: [0, 0, 0, 0] } };
        break;
      default:
        return [AckResult.INVALID, Reason.NONE];
    }
    this.emitCal();
    return [AckResult.OK, Reason.NONE];
  }

  private calOption = 0;

  private calCapture(): [number, number] {
    const c = this.cal;
    if (!c) return [AckResult.REJECTED, Reason.NOT_CALIBRATING];
    const d = c.data;
    if (d.kind === "accel") this.accelCaptured();
    else if (d.kind === "flow" && c.step === 1) {
      d.tofOffMm = d.tofMm;
      c.step = 2;
      c.state = CalState.RUNNING;
      c.t = 0;
    } else if (d.kind === "battery") {
      c.state = CalState.DONE;
      c.step = 3;
    } else if (d.kind === "sticks") {
      if (c.step === 1) { c.step = 2; c.state = CalState.RUNNING; c.t = 0; }
      else {
        // as the firmware (control/cal_sticks.c): 350 us each side of the centre, the throttle 700 us over its range
        const ok = d.max[0] - d.min[0] > 700 && [1, 2, 3].every((i) => d.min[i] < d.centre[i] - 350 && d.max[i] > d.centre[i] + 350);
        if (!ok) return [AckResult.REJECTED, Reason.OUT_OF_RANGE];
        c.step = 3; c.state = CalState.DONE; d.auxPos = [2, 3, 2, 0]; c.quality = 100;
      }
    } else return [AckResult.INVALID, Reason.NONE];
    this.emitCal();
    return [AckResult.OK, Reason.NONE];
  }

  private accelCaptured() {
    const c = this.cal!;
    const d = c.data as Extract<M.CalibData, { kind: "accel" }>;
    d.doneMask |= 1 << d.current;
    d.stillPct = 0;
    c.t = 0;
    if (d.doneMask === 0x3f) {
      c.state = CalState.DONE;
      c.step = 3;
      c.progress = 100;
      c.quality = 96;
      d.offsetMg = [12, -8, 21];
      d.scale = [1.002, 0.998, 1.004];
      d.fitErrPct = 0.4;
    } else {
      d.current = [0, 1, 2, 3, 4, 5].find((i) => !(d.doneMask & (1 << i)))!;
      c.progress = Math.round((100 * popcount(d.doneMask)) / 6);
    }
  }

  private calSetRef(type: number, idx: number, v: number): [number, number] {
    const c = this.cal;
    if (!c || c.type !== type) return [AckResult.REJECTED, Reason.NOT_CALIBRATING];
    const d = c.data;
    if (d.kind === "battery" && idx === 0) {
      // the firmware refuses a voltage more than ±30 % from its own reading
      if (v < 2.5 || v > 30 || Math.abs(v / this.vbat() - 1) > 0.3) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
      this.scaleV = +(this.scaleV * (v / this.vbat())).toFixed(1);
      d.scaleV = this.scaleV;
      d.vbatV = v;
      c.step = 2;
    } else if (d.kind === "battery" && idx === 1) {
      if (!d.usedMah) return [AckResult.REJECTED, Reason.OUT_OF_RANGE]; // no flight recorded
      const ratio = v / d.usedMah;
      if (v < 50 || v > 20000 || ratio < 0.5 || ratio > 2) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
      // the firmware scales the current with the scale the flight was counted with
      this.scaleI = +((this.lastFlightScaleI * v) / d.usedMah).toFixed(4);
      d.scaleI = this.scaleI;
      c.step = 3;
      c.state = CalState.DONE;
    } else if (d.kind === "level") {
      if (Math.abs(v) > 5) return [AckResult.INVALID, Reason.OUT_OF_RANGE];
      if (idx === 0) d.trimRollDeg = v;
      else d.trimPitchDeg = v;
    } else return [AckResult.INVALID, Reason.NONE];
    this.emitCal();
    return [AckResult.OK, Reason.NONE];
  }

  private stepCal(dt: number) {
    const c = this.cal;
    if (!c) return;
    c.t += dt;
    const d = c.data;
    switch (d.kind) {
      case "accel":
        if (c.state === CalState.WAITING_USER) {
          d.stillPct = clamp(Math.round((c.t / 2) * 100), 0, 100);
          if (c.t >= 2.2) this.accelCaptured();
        }
        break;
      case "level":
        if (c.state === CalState.RUNNING) {
          d.rollDeg = -0.3 + noise(0.04);
          d.pitchDeg = 0.5 + noise(0.04);
          d.remainingMs = Math.max(0, Math.round(5000 - c.t * 1000));
          c.progress = clamp(Math.round((c.t / 5) * 100), 0, 100);
          if (c.t >= 5) {
            c.state = CalState.DONE;
            c.step = 3;
            c.quality = 95;
            d.trimRollDeg = -0.3;
            d.trimPitchDeg = 0.5;
          }
        }
        break;
      case "gyro":
        if (c.state === CalState.RUNNING) {
          d.remainingMs = Math.max(0, Math.round(5000 - c.t * 1000));
          c.progress = clamp(Math.round((c.t / 5) * 100), 0, 100);
          if (c.t >= 5) {
            c.state = CalState.DONE;
            c.step = 2;
            c.quality = 97;
            d.biasDps = [0.02, 0.01, -0.03];
            d.noiseDps = 0.04;
          }
        }
        break;
      case "compass":
        if (c.state === CalState.RUNNING) {
          const n = Math.min(36, Math.floor(c.t * 3.2));
          const order = [0, 12, 24, 1, 13, 25, 2, 14, 26, 3, 15, 27, 4, 16, 28, 5, 17, 29, 6, 18, 30, 7, 19, 31, 8, 20, 32, 9, 21, 33, 10, 22, 34, 11, 23, 35];
          d.coverage = d.coverage.map((_, i) => order.indexOf(i) < n);
          c.progress = Math.round((n / 36) * 100);
          if (n >= 36) {
            c.state = CalState.DONE;
            c.step = 3;
            d.qualityFc = this.calOption === 2 ? null : 88;
            d.qualityGps = d.interfGps === null || this.calOption === 1 ? null : 96;
            d.interfFc = 11;
            d.interfGps = d.interfGps === null ? null : 4;
            c.quality = Math.max(d.qualityFc ?? 0, d.qualityGps ?? 0);
          }
        }
        break;
      case "flow":
        if (c.step === 1) d.tofMm = 12 + Math.round(noise(1));
        else if (c.state === CalState.RUNNING) {
          d.heightMm = 960 + Math.round(noise(15));
          d.flowQ = 84 + Math.round(noise(3));
          d.matchPct = clamp(Math.round(60 + c.t * 6), 0, 93);
          if (c.t > 4) d.axesDone |= 1;
          if (c.t > 8) d.axesDone |= 2;
          c.progress = clamp(Math.round((c.t / 8) * 100), 0, 100);
          if (c.t > 8) {
            c.state = CalState.DONE;
            c.step = 3;
            c.quality = 90;
            d.scaleX = 1.03;
            d.scaleY = 1.01;
          }
        }
        break;
      case "battery":
        if (c.step === 1) d.vbatV = this.vbat();
        break;
      case "motors":
        d.motor = this.motorTest ? this.motorTest.motor : 0;
        d.spinning = !!this.motorTest;
        d.revMask = this.motorRev;
        d.okMask = this.motorOk;
        break;
      case "sticks":
        if (c.step === 2) {
          const k = clamp(c.t / 6, 0, 1);
          const span = (lo: number, hi: number) => [Math.round(1500 - (1500 - lo) * k), Math.round(1500 + (hi - 1500) * k)];
          const lims = [[988, 2012], [990, 2010], [989, 2011], [987, 2013]].map(([lo, hi], i) => (i === 1 ? span(lo, Math.min(hi, 1946 + 64 * clamp(c.t - 6, 0, 1))) : span(lo, hi)));
          d.min = lims.map((x) => x[0]);
          d.max = lims.map((x) => x[1]);
          c.progress = Math.round(k * 100);
        }
        break;
    }
  }

  /* ================================================================ */
  /* Simulation step                                                   */
  /* ================================================================ */

  tick(dt: number) {
    this.t += dt;
    this.lastTickAt = Date.now();
    const started = this.firmware.step(this.t);
    if (started) { this.fw = started; this.onSubscribe(); }
    if (this.firmware.off) { this.out = []; this.usbOut = []; return; }
    this.stepFlight(dt);
    this.stepCal(dt);
    this.stepBattMonitor();
    this.stepLog(dt);
    if (this.motorTest && this.t > this.motorTest.until) this.motorTest = null;
    this.schedule(dt);
  }

  private vbat() {
    const full = 4.2, empty = 3.3;
    const soc = clamp(1 - this.usedMah / PACK_MAH, 0, 1);
    const ocv = empty + (full - empty) * (0.15 + 0.85 * soc) - 0.1 * (1 - soc) ** 3;
    const sag = this.current * 0.012 / this.cells;
    return (ocv - sag) * this.cells * (this.scaleV / 110);
  }

  private stepNoSticks(silent: number, dt: number) {
    const act = this.noSticks.step({
      watched: this.armed && this.inAir && !this.elrsActive && !this.killedFall, link: silent < 0.5,
      stale: this.t - this.rcT > 0.25, auto: this.auto === AutoAction.GUIDED ? AutoAction.NONE : this.auto, dt, hoverS: this.p("fsHoverTime"),
    });
    if (act === null) return;
    this.auto = act;
    if (act === AutoAction.NONE) return;
    if (act === AutoAction.LAND) {
      this.rec.reason = 9;
      this.recLanding = true;
    }
    this.event(EventLevel.ERROR, EventCode.NO_STICKS, "No sticks from the app", act);
  }

  private stepFlight(dt: number) {
    // ---- app link failsafe (radio in control: the app link does not matter) ----
    const silent = this.t - this.lastAppMsg;
    this.stepRecord(silent);
    // a battery failsafe that is landing the drone is not replaced by the app-link failsafe (firmware 0.5.0)
    const battOwns = !!(this.failsafe & FS.BATTERY) && (this.auto === AutoAction.LAND || this.auto === AutoAction.RTH);
    const keep = this.keepsLand();
    if (this.armed && this.inAir && !this.elrsActive && keep && silent > 1) { this.auto = AutoAction.LAND; this.landLocked = true; }
    if (this.armed && this.inAir && !this.elrsActive && !battOwns) {
      const landing = (this.hoverEnds() && this.auto === AutoAction.LAND) || this.auto === AutoAction.RTH;   // ht_keep()
      if (silent > (keep || !this.hoverEnds() ? 3 : this.p("fsHoverTime")) && !this.fsLong) {
        const a = this.p("fsAppLong");
        if (!keep && !landing) this.auto = a === 2 && this.canRth() ? AutoAction.RTH : a === 0 ? AutoAction.HOLD : AutoAction.LAND;   // 0: up to 0.21
        this.failsafe |= FS.APP_LINK;
        this.fsLong = true;
        this.event(EventLevel.ERROR, EventCode.FAILSAFE_APP_LINK, "App link lost");
      } else if (silent > 1 && !(this.failsafe & FS.APP_LINK)) {
        if (!keep && !landing) this.auto = this.p("fsAppShort") === 1 ? AutoAction.LAND : AutoAction.HOLD;
        this.failsafe |= FS.APP_LINK;
      } else if (silent < 0.5 && this.failsafe & FS.APP_LINK) {
        this.failsafe &= ~FS.APP_LINK;
        if (this.auto === AutoAction.HOLD && !this.fsLong) this.auto = AutoAction.NONE;
        this.fsLong = false;
      }
    }
    if (fwAtLeast(this.fw, [0, 28, 0])) this.stepNoSticks(silent, dt);

    // ---- battery warnings ----
    // as the firmware (HANDOVER §6 + firmware 0.5.0): one event per level crossed, the level is
    // latched while armed; CRITICAL in air -> RTH (GNSS + home) or LAND once, EVENT 31 then 22;
    // EMERGENCY -> LAND locked. The firmware also filters the cell voltage for 2 s first.
    const cell = this.vbat() / this.cells;
    const lvl = cell < this.p("battEmerg") ? BattWarn.EMERGENCY : cell < this.p("battCrit") ? BattWarn.CRITICAL : cell < this.p("battWarn") ? BattWarn.LOW : BattWarn.OK;
    if (lvl > this.battLevel) {
      const mv = Math.round(cell * 1000);
      if (lvl === BattWarn.LOW) this.event(EventLevel.WARN, EventCode.BATTERY_LOW, "Battery low", mv);
      if (lvl === BattWarn.CRITICAL) this.event(EventLevel.ERROR, EventCode.BATTERY_CRITICAL, "Battery critical", mv);
      if (lvl === BattWarn.EMERGENCY) this.event(EventLevel.CRITICAL, EventCode.BATTERY_EMERGENCY, "Battery emergency: landing", mv);
      this.battLevel = lvl;
    } else if (!this.armed && lvl < this.battLevel) this.battLevel = lvl;
    if (this.armed && this.inAir) {
      if (this.battLevel >= BattWarn.CRITICAL && !(this.failsafe & FS.BATTERY)) {
        this.failsafe |= FS.BATTERY;
        if (this.auto !== AutoAction.LAND && this.auto !== AutoAction.RTH)
          this.auto = (this.p("battCritAct") === 2 || !fwAtLeast(this.fw, [0, 49, 1])) && this.canRth() ? AutoAction.RTH : AutoAction.LAND;
        this.event(EventLevel.ERROR, EventCode.FAILSAFE_BATTERY, "Battery failsafe", this.auto);
      }
      if (this.battLevel >= BattWarn.EMERGENCY) {
        this.battLock = true;
        this.failsafe |= FS.BATTERY;
        this.auto = AutoAction.LAND;
      }
    }

    // ---- killed: falls ----
    if (this.killedFall) {
      this.vz -= 9.81 * dt;
      this.alt += this.vz * dt;
      if (this.alt <= 0) {
        this.alt = 0;
        this.vz = 0;
        this.killedFall = false;
        this.inAir = false;
      }
    }

    // stale RC (> 0.25 s, HANDOVER §6): neutral attitude; the collective keeps its last value in
    // the air and drops to idle on the ground (a stale stick must never lift the drone off)
    const rcStale = this.t - this.rcT > 0.25;
    const sticks = rcStale ? { throttle: this.inAir ? this.rc.throttle : -1000, yaw: 0, pitch: 0, roll: 0 } : this.rc;
    const thr = sticks.throttle / 1000, yawIn = sticks.yaw / 1000, pIn = sticks.pitch / 1000, rIn = sticks.roll / 1000;
    const manual = this.auto === AutoAction.NONE && this.armed && this.inAir && silent < 1;
    // ACRO / ANGLE: the throttle stick is the collective (it does not spring back, centre = hover) and
    // there is no altitude or velocity loop: the pilot flies thrust and attitude directly
    const collective = (this.mode === FlightMode.ANGLE || this.mode === FlightMode.ACRO) &&
      this.armed && !this.killedFall && this.auto === AutoAction.NONE;
    const beginner = this.p("beginner") ? 0.5 : 1;
    const maxH = this.hSpeed(beginner);
    let tgtVN = 0, tgtVE = 0, tgtVz = 0;
    if (this.guided.on && (!this.armed || this.auto !== AutoAction.GUIDED)) this.guidedOver(3, this.auto);
    else if (this.guided.on && (this.elrsActive || (!rcStale && this.sticksMoved()))) this.guidedOver(2, AutoAction.NONE);
    const h = this.heading * D2R;

    // HOLD (pause) ends as soon as the pilot moves the sticks by more than 30 % (§7.5). The throttle
    // counts from where it was when HOLD began: in ACRO / ANGLE it is the collective, not centred (fc_core.c)
    if (this.auto === AutoAction.HOLD && !this.holdPrev) this.holdThr = thr;
    this.holdPrev = this.auto === AutoAction.HOLD;
    this.stepFence();
    if (this.auto === AutoAction.RTH && !this.rthOn) {
      this.rth.start(this.homeIn());
      this.sticksWait = true;
      this.event(EventLevel.INFO, EventCode.RTH_STARTED, "Return to home");
    }
    this.rthOn = this.auto === AutoAction.RTH;
    const pushed = Math.abs(pIn) > 0.3 || Math.abs(rIn) > 0.3, pilot = silent < 0.5 && !(this.failsafe & FS.APP_LINK);
    if (!pushed && !rcStale) this.sticksWait = false;
    if (this.rthOn && pilot && pushed && !this.sticksWait && this.p("rthStickCancel")) this.auto = AutoAction.NONE;
    if (this.auto === AutoAction.HOLD && !this.sticksWait && silent < 0.5 && !(this.failsafe & FS.APP_LINK) &&
        (Math.abs(pIn) > 0.3 || Math.abs(rIn) > 0.3 || Math.abs(yawIn) > 0.3 || Math.abs(thr - this.holdThr) > 0.3)) this.auto = AutoAction.NONE;
    // after a touchdown the motors stay at idle until disarm or until the stick is at the bottom (§7.3)
    if (this.landIdle && !rcStale && thr < -0.9) this.landIdle = false;

    if (this.armed && !this.killedFall) {
      if (this.auto === AutoAction.FLIP) {
        // climb 0.18 s, one turn in ~0.3 s, recover: the HUD shows the rotation, then the starting height
        this.flipT += dt;
        tgtVz = this.flipT < 0.18 ? 1 : this.flipT < 0.5 ? -0.5 : 0;
        if (this.flipT >= 0.9) {
          this.auto = AutoAction.NONE;
          this.event(EventLevel.INFO, EventCode.FLIP_DONE, "Flip done");
        }
      } else if (this.auto === AutoAction.LAUNCH) {
        // in the hand, motors stopped; after 3 s the simulator tosses it: released, then the height held
        this.launchT += dt;
        if (!this.inAir && this.launchT >= 3) {
          this.inAir = true;
          this.alt = Math.max(this.alt, 1.3);
          this.event(EventLevel.INFO, EventCode.LAUNCH_RELEASED, "Launched");
          this.auto = AutoAction.NONE;
          this.mode = this.sensors & (SENSOR.GNSS | SENSOR.FLOW) ? FlightMode.POS_HOLD : FlightMode.ALT_HOLD;
        }
      } else if (this.auto === AutoAction.TAKEOFF) {
        tgtVz = this.alt < this.takeoffTarget - 0.05 ? 0.6 : 0;
        if (this.alt >= this.takeoffTarget - 0.05) {
          this.auto = AutoAction.NONE;
          this.mode = this.sensors & (SENSOR.GNSS | SENSOR.FLOW) ? FlightMode.POS_HOLD : FlightMode.ALT_HOLD;
        }
      } else if (this.guided.on) {
        const g = this.guided.step(dt, this.here(), maxH);
        tgtVN = g.vN; tgtVE = g.vE; tgtVz = g.vz;
        this.heading = wrap360(this.heading + g.turn * dt);
        if (g.done) {
          this.event(EventLevel.INFO, EventCode.GUIDED_DONE, "Move done", this.guided.id);
          this.guided.id = 0;
        }
      } else if (this.auto === AutoAction.LAND) {
        tgtVz = -(this.alt < 1 ? 0.3 : this.p("landSpeed"));
      } else if (this.auto === AutoAction.RTH) {
        const go = this.rth.step(this.homeIn());
        tgtVN = go.vN; tgtVE = go.vE; tgtVz = go.vz;
        if (go.land) this.auto = AutoAction.LAND;
        this.heading = wrap360(this.heading + yawIn * this.stickMax("maxYawRate") * dt);
      } else if (collective) {
        this.stepCollective(dt, thr, yawIn, pIn, rIn, beginner);
      } else if (manual) {
        const fwd = pIn * maxH, right = rIn * maxH;
        tgtVN = fwd * Math.cos(h) - right * Math.sin(h);
        tgtVE = fwd * Math.sin(h) + right * Math.cos(h);
        tgtVz = Math.abs(thr) < 0.05 ? 0 : thr * this.p("maxClimb") * beginner;
        this.heading = wrap360(this.heading + yawIn * this.stickMax("maxYawRate") * beginner * dt);
        if (this.mode === FlightMode.ALT_HOLD || this.mode === FlightMode.ANGLE || this.mode === FlightMode.ACRO) {
          // no position hold: the drone keeps drifting with the wind
          tgtVN += 0.4;
        } else if (this.canRth()) [tgtVN, tgtVE] = fenceCut(tgtVN, tgtVE, this.posN, this.posE, this.p("gfMaxDist"));
      }
      if (this.alt >= this.ceiling().m && tgtVz > 0) tgtVz = 0;
    }

    if (!this.killedFall && !collective) {
      this.vN = approach(this.vN, tgtVN, 2, dt);
      this.vE = approach(this.vE, tgtVE, 2, dt);
      this.vz = approach(this.vz, this.inAir ? tgtVz : 0, 3, dt);
      this.posN += this.vN * dt;
      this.posE += this.vE * dt;
      if (this.inAir) this.alt = Math.max(0, this.alt + this.vz * dt);
    }

    // touchdown
    if (this.inAir && this.alt <= 0.02 && this.vz <= 0 && this.auto !== AutoAction.TAKEOFF &&
        !(collective && this.collectiveThr >= 0.05)) {   // ACRO / ANGLE: touchdown with the stick at the bottom, as fc_core.c
      this.inAir = false;
      this.alt = 0;
      this.vz = 0;
      if (this.auto === AutoAction.LAND) this.event(EventLevel.INFO, EventCode.LANDED, "Landed");
      this.auto = AutoAction.NONE;
      this.landedT = 0;
      this.landIdle = this.armed;
    }
    if (this.armed && this.auto === AutoAction.STAND) this.stepStand(dt);
    else if (this.armed && !this.inAir) {
      this.landedT += dt;
      if (this.landedT > this.p("autoDisarm") && this.flightTime > 0) {
        this.disarm(DisarmCause.LANDED);
        this.flightTime = 0;
      } else if (this.flightTime === 0 && this.auto !== AutoAction.LAUNCH && this.landedT > 10) {
        this.disarm(DisarmCause.NO_TAKEOFF);   // fc_core.c FC_NO_TAKEOFF_MS: armed on the ground, never took off
      } else if (!this.elrsActive && this.t - this.lastAppMsg > 3) {
        this.disarm(DisarmCause.APP_LINK);     // fc_core.c FC_GROUND_DISARM_MS: armed on the ground, app silent
      }
    }
    if (this.armed && this.inAir) this.flightTime += dt;

    // attitude follows the horizontal acceleration (the hold modes and the automatic actions;
    // in ACRO / ANGLE the attitude is the pilot's, set in stepCollective)
    if (this.auto === AutoAction.FLIP && this.flipT >= 0.18 && this.flipT < 0.5) {
      const a = wrap180(((this.flipT - 0.18) / 0.32) * 360);
      if (this.flipAxis <= 1) this.roll = this.flipAxis === 0 ? a : -a;
      else this.pitch = this.flipAxis === 2 ? -a : a;          // the HUD's pitch is + nose up
    } else if (!collective) {
      const aN = (tgtVN - this.vN) * 2, aE = (tgtVE - this.vE) * 2;
      const aF = aN * Math.cos(h) + aE * Math.sin(h), aR = -aN * Math.sin(h) + aE * Math.cos(h);
      this.pitch = approach(this.pitch, this.inAir ? clamp(Math.atan2(aF, 9.81) / D2R, -this.stickMax("maxTilt"), this.stickMax("maxTilt")) : 0, 6, dt);
      this.roll = approach(this.roll, this.inAir ? clamp(Math.atan2(aR, 9.81) / D2R, -this.stickMax("maxTilt"), this.stickMax("maxTilt")) : 0, 6, dt);
      this.collectiveThr = this.inAir ? HOVER_THR : 0;
    }

    // power
    const hover = 10;
    const spin = !this.armed ? 0.12
      : collective ? (this.inAir || this.collectiveThr > 0.05 ? hover * Math.max(0.2, (this.collectiveThr / HOVER_THR) ** 1.5) : 0.6)
      : this.inAir ? hover * (1 + 0.6 * Math.max(0, this.vz) + 0.05 * Math.hypot(this.vN, this.vE)) : 0.6;
    this.current = approach(this.current, spin + (this.motorTest ? 0.8 : 0), 4, dt);
    this.usedMah += (this.current * this.scaleI * 1000 * dt) / 3600;
  }

  /* ================================================================ */
  /* Telemetry                                                         */
  /* ================================================================ */

  private schedule(dt: number) {
    const every = (key: string, hz: number, fn: () => void) => {
      this.acc[key] = (this.acc[key] ?? 0) + dt * hz;
      while (this.acc[key] >= 1) {
        this.acc[key] -= 1;
        fn();
      }
    };
    every("state", 240 / Math.max(1, this.decim), () => this.emitState());
    every("status", this.rates.status, () => this.emitStatus());
    every("flight", this.rates.flight, () => this.emitFlight());
    every("power", this.rates.power, () => this.emitPower());
    every("nav", this.rates.nav, () => this.emitNav());
    every("motors", this.rates.motors, () => this.emitMotors());
    every("system", this.rates.system, () => this.emitSystem());
    every("checks", this.armed ? 0.5 : this.rates.checks, () => this.emit(FT.CHECKS, M.encodeChecks(this.checks())));
    every("caps", this.rates.caps, () => this.emitCaps());
    every("init", 1, () => this.emit(FT.INIT, new Uint8Array(137)));
    if (this.cal) every("cal", 10, () => this.emitCal());
    else this.acc.cal = 0;
  }

  private emitCaps() {
    this.emit(FT.CAPS, M.encodeCaps({
      proto: 2, fw: this.fw, hwRev: "H", model: this.outdoor ? Model.OUTDOOR : Model.INDOOR, sensors: this.sensors,
      nMotors: this.nMotors, frame: this.layout[0], cells: this.cells, name: this.name, serial: this.outdoor ? "ACW-0001" : "ACW-0002",
    }));
  }

  private emitParam(id: number) {
    if (id === PARAM_BY_KEY.fsHoverTime.id && !this.hoverEnds()) return;
    if (id === PARAM_BY_KEY.battCritAct.id && !fwAtLeast(this.fw, [0, 49, 1])) return;
    const idx = PARAMS.findIndex((p) => p.id === id);
    const v = this.params.get(id)!;
    this.emit(FT.PARAM, M.encodeParam({ id, value: v, flags: Math.abs(v - (this.saved.get(id) ?? v)) > 1e-6 ? 1 : 0, index: idx, count: PARAMS.length }));
  }

  private emitCal() {
    const c = this.cal;
    if (!c) return;
    this.emit(FT.CALIB, M.encodeCalib({ type: c.type, state: c.state, step: c.step, progress: c.progress, quality: c.quality, reason: c.reason, data: c.data }));
  }

  private emitState() {
    const yaw = -this.heading * D2R; // NWU: + = counter-clockwise from north
    const q = eulerToQuat(this.roll * D2R + noise(0.002), this.pitch * D2R + noise(0.002), yaw);
    this.emit(FT.STATE, M.encodeState({
      seq: (this.seq = (this.seq + this.decim) & 0xffff), tUs: Math.round(this.t * 1e6) >>> 0, q,
      bias: [0.0003, 0.0002, -0.0005], acc: [noise(0.02), noise(0.02), 1 + noise(0.02)], gyro: [noise(0.01), noise(0.01), noise(0.01)],
      mag: [22 + noise(0.5), -3 + noise(0.5), 39 + noise(0.5)], flags: 0x01 | (this.inAir ? 0 : 0x20),
    }));
  }

  private emitStatus() {
    this.emit(FT.STATUS, M.encodeStatus({
      uptimeMs: Math.round(this.t * 1000), irqCount: Math.round(this.t * 480), busErr: 0, fifoOvr: 0, tlmDrop: 0, uartDrop: 0,
      procCycMax: 18000, nGyro: Math.round(this.t * 960), nAcc: Math.round(this.t * 960), nMag: Math.round(this.t * 100),
      wordsMax: 6, calibCount: 480, imuInit: 0, running: 1, bleDrop: 0, bleMtu: 247, bleState: 3, bleErr: 0,
    }));
  }

  private emitFlight() {
    const dist = Math.hypot(this.posN, this.posE);
    const gnss = !!(this.sensors & SENSOR.GNSS);
    const flags = (this.inAir ? FF.IN_AIR : FF.LANDED) | (this.homeSet && gnss ? FF.HOME_SET : 0) | FF.GEOFENCE_ON | (this.p("beginner") ? FF.BEGINNER : 0) |
      (!this.armed && this.p("armRequireChecks") && !this.checks().ready ? FF.ARM_BLOCKED : 0);
    this.emit(FT.FLIGHT, M.encodeFlight({
      arm: this.armed ? ArmState.ARMED : ArmState.DISARMED, mode: this.mode, auto: this.auto, failsafe: this.failsafe, flags,
      input: this.elrsActive ? InputSource.ELRS : this.t - this.lastAppMsg < 1 ? InputSource.APP : InputSource.NONE,
      flightTimeS: Math.round(this.flightTime), altRelM: this.alt, vzMs: this.vz, groundSpeedMs: Math.hypot(this.vN, this.vE),
      headingDeg: this.heading, homeDistM: gnss && this.homeSet ? Math.round(dist) : null,
      homeBearingDeg: wrap360(Math.atan2(-this.posE, -this.posN) / D2R), rthEtaS: this.canRth() && this.inAir ? Math.round(homeEta(this.homeIn(), this.p("landSpeed"))) : null,
    }));
  }

  private emitPower() {
    if (this.battMonitorLost) return; // the BattTask stopped: no POWER
    const v = this.vbat();
    const cell = v / this.cells;
    const pct = clamp(Math.round(((cell - 3.3) / 0.9) * 100), 0, 100);
    const warn = this.battLevel;
    // remaining time: only armed, with a current sensor and a capacity (param 23), as the firmware
    const cap = this.p("battCapacity");
    this.emit(FT.POWER, M.encodePower({
      vbatV: v, currentA: this.current, usedMah: Math.round(this.usedMah), cells: this.cells, cellV: cell, pct,
      remainS: this.armed && cap > 0 && this.sensors & SENSOR.CURRENT ? Math.max(0, Math.round(((cap * 0.8 - this.usedMah) / Math.max(0.1, this.current * 1000)) * 3600)) : null, warn,
    }));
  }

  private emitNav() {
    const gnss = !!(this.sensors & SENSOR.GNSS);
    const lat0 = 40.837, lon0 = 14.248;
    this.emit(FT.NAV, M.encodeNav({
      fix: gnss ? 3 : 0xff, sats: gnss ? 14 : 0, hdop: gnss ? 0.8 : 0,
      lat: gnss ? lat0 + this.posN / 111320 : 0, lon: gnss ? lon0 + this.posE / (111320 * Math.cos(lat0 * D2R)) : 0,
      altMslM: gnss ? 36.7 + this.alt : 0, velNed: [this.vN, this.vE, -this.vz],
      tofM: this.alt < 4 ? Math.max(0.012, this.alt + 0.012) : null, flowQ: this.alt < 4 ? clamp(Math.round(84 - this.alt * 8 + noise(2)), 0, 100) : 42,
      baroHpa: 1013.25 - this.alt * 0.12 - 6.4, windMs: gnss ? 3.1 : null,
    }));
  }

  private emitMotors() {
    const esc = !!(this.sensors & SENSOR.ESC_TLM);
    const base = this.armed ? (this.inAir ? 55 + this.vz * 8 : 8) : 0;
    const motors = Array.from({ length: this.nMotors }, (_, i) => {
      const test = this.motorTest && this.motorTest.motor === i + 1 ? this.motorTest.pct : 0;
      const out = clamp(Math.round(base + (this.inAir ? noise(2) : 0) + test), 0, 100);
      return { rpm: esc ? Math.round(out * 200 + (out ? noise(80) : 0)) : null, tempC: esc ? Math.round(30 + out / 5) : null, outPct: out };
    });
    this.emit(FT.MOTORS, M.encodeMotors({ motors }));
  }

  private emitSystem() {
    this.emit(FT.SYSTEM, M.encodeSystem({
      lq: this.elrsLinked ? 100 : null, rssi: -68, snr: 9, pktRateHz: this.elrsLinked ? 250 : 0, txPowerMw: this.elrsLinked ? 100 : 0, cpuPct: 46,
      loopHz: 960, jitterUs: 6, logPct: this.logPct(), imuTempC: 38.4, vibrationG: this.inAir ? 0.21 : 0.02, accClip: 0, attUncDeg: 0.6,
      estFlags: 0x01 | (this.compassCalibrated ? 0 : 0x08), magInterfPct: this.compassCalibrated ? 4 : 18,
      heapMinFree: 19400, stackMinFree: 412, stackMinTask: "imu",
    }));
  }

  /* ================================================================ */
  /* Battery monitor                                                   */
  /* ================================================================ */

  private stepBattMonitor() {
    if (this.battMonitorLost && !this.battMonitorLostSent) {
      this.battMonitorLostSent = true;
      this.event(EventLevel.ERROR, EventCode.BATTERY_MONITOR_LOST, "Battery monitor lost");
    }
    if (!this.battMonitorLost) this.battMonitorLostSent = false;
  }

  /* ================================================================ */
  /* Flight log                                                        */
  /* ================================================================ */

  private logPct() {
    const bytes = this.logs.reduce((n, l) => n + l.w.bytes, 0);
    return Math.min(100, Math.round((bytes / (16 * 1024 * 1024)) * 100));
  }

  /** Records as LogTask does: logMode 1 = while armed (+1 s), 2 = always; paused 5 s after a log command. */
  private stepLog(dt: number) {
    const mode = Math.round(this.p("logMode"));
    const paused = this.t - this.logCmdT < 5 && !this.armed;
    let want = mode === 2 || (mode === 1 && (this.armed || this.t - this.disarmT < 1));
    if (paused) want = false;
    if (want && !this.logOpen) this.openLog();
    if (!want && this.logOpen) this.closeLog();
    const L = this.logOpen;
    if (L) {
      const tick = (key: string, hz: number, fn: () => void) => {
        this.acc[key] = (this.acc[key] ?? 0) + dt * hz;
        while (this.acc[key] >= 1) {
          this.acc[key] -= 1;
          fn();
        }
      };
      tick("log50", 50, () => this.logFast(L.w));
      if (this.sensors & SENSOR.ESC_TLM) tick("log20", 20, () => this.logMotors(L.w, this.uptimeMs(), this.armed ? (this.inAir ? 55 : 8) : 0));
      tick("log10", 10, () => this.logSlow(L.w));
    }
    this.stepLogRead();
  }

  /** LR_TIME, as log_task.c: after LR_INFO and when SET_TIME arrives during a log */
  private logTime(w: LogWriter) {
    if (!this.wallclock) return;
    const now = this.uptimeMs(), u = this.wallclock.unixMs + (now - this.wallclock.atMs);
    w.record(LR.TIME, { t_ms: now, unix_s: Math.floor(u / 1000), ms: u % 1000, tz_min: this.wallclock.tzMin });
  }

  private openLog() {
    const t0 = this.uptimeMs();
    const id = this.logNextId++;
    const L: SimLog = { id, t0Ms: t0, w: new LogWriter(id, t0, this.logSerial), active: true };
    L.w.record(LR.INFO, { fw0: 0, fw1: 5, fw2: 0, hw_rev: "S".charCodeAt(0), format: 1, t0_ms: t0, sensors: this.sensors, name: this.name });
    this.logTime(L.w);
    this.preEvents.filter((e) => t0 - e.t < 2000).forEach((e) => L.w.record(LR.EVENT, { t_ms: e.t, level: e.level, code: e.code, arg: e.arg }));
    this.preEvents = [];
    this.logs.push(L);
    this.logOpen = L;
  }

  private closeLog() {
    if (!this.logOpen) return;
    this.logOpen.active = false;
    this.logSerial += this.logOpen.w.bytes / 4096;
    this.logOpen = null;
  }

  private logFast(w: LogWriter) {
    const t = this.uptimeMs();
    const q = eulerToQuat(this.roll * D2R, this.pitch * D2R, -this.heading * D2R);
    w.record(LR.ATT, {
      t_ms: t, qw: q[0] * 32767, qx: q[1] * 32767, qy: q[2] * 32767, qz: q[3] * 32767,
      gx: noise(8), gy: noise(8), gz: noise(8), ax: noise(20), ay: noise(20), az: 1000 + noise(20),
    });
    const tof = this.alt < 4 ? Math.max(12, this.alt * 1000 + 12) : 0xffff;
    w.record(LR.VERT, {
      t_ms: t, h_mm: this.alt * 1000, vz_mms: this.vz * 1000, h_sp_mm: this.inAir ? this.takeoffTarget * 1000 : 0, vz_sp_mms: 0,
      thrust: this.inAir ? 120 + this.vz * 30 : this.armed ? 20 : 0, tof_mm: this.sensors & SENSOR.TOF ? tof : 0xffff,
      flow_q: this.sensors & SENSOR.FLOW ? clamp(Math.round(84 - this.alt * 8), 0, 100) : 0xff, baro_pa: Math.round((1013.25 - this.alt * 0.12 - 6.4) * 100),
      flags: 1 | (tof !== 0xffff ? 2 : 0) | (this.inAir ? 0 : 4) | (this.sensors & SENSOR.FLOW ? 8 : 0) | (this.inAir ? 16 : 0),
    });
  }

  private logMotors(w: LogWriter, t: number, out: number) {
    const r: Record<string, number> = { t_ms: t, motors: this.nMotors, poles: 14, suspect: 0, lost: 0, miss0: 0, miss1: 0 };
    for (let i = 0; i < 8; i++) {
      const on = i < this.nMotors, pct = on ? clamp(Math.round(out + (out > 20 ? noise(2) : 0)), 0, 100) : 0;
      r[`pct${i}`] = pct;
      r[`erpm${i}`] = on ? Math.round(pct * 14 + (pct ? noise(6) : 0)) : 0xffff;      // 100 rpm: 200 rpm of the motor for each %
      r[`temp${i}`] = on ? Math.round(30 + pct / 5) : -128;
    }
    w.record(LR.MOTOR, r);
  }

  private logSlow(w: LogWriter) {
    const t = this.uptimeMs();
    w.record(LR.FLIGHT, {
      t_ms: t, armed: this.armed ? 1 : 0, mode: this.mode, autom: this.auto, failsafe: this.failsafe, flags: (this.inAir ? 1 : 2),
      thr: this.rc.throttle / 10, yaw: this.rc.yaw / 10, pitch: this.rc.pitch / 10, roll: this.rc.roll / 10,
      silence_ms: Math.min(65535, (this.t - this.lastAppMsg) * 1000),
    });
    w.record(LR.EST, { t_ms: t, bx: 3, by: 2, bz: -5, att_unc_cdeg: 60, vib_mg: this.inAir ? 210 : 20, loop_hz: 960, jitter_us: 6, cpu_pct: 46, mag_interf_pct: this.compassCalibrated ? 4 : 18 });
    if (!this.battMonitorLost) {
      const v = this.vbat();
      w.record(LR.POWER, {
        t_ms: t, vbat_mv: v * 1000, current_ca: this.current * 100, used_mah: this.usedMah, cell_mv: (v / this.cells) * 1000,
        cell_rest_mv: (v / this.cells + this.current * 0.012) * 1000, pct: clamp(Math.round(((v / this.cells - 3.3) / 0.9) * 100), 0, 100),
        level: this.battLevel, r_cell_mohm: 30, cells: this.cells | 0x80,
      });
    }
  }

  /** A finished flight of `durS` seconds at `hM` metres, for the logs already on the drone. */
  private syntheticLog(durS: number, hM: number): SimLog {
    const id = this.logNextId++;
    const t0 = 5000 + id * 3000;
    const w = new LogWriter(id, t0, this.logSerial);
    w.record(LR.INFO, { fw0: 0, fw1: 5, fw2: 0, hw_rev: "S".charCodeAt(0), format: 1, t0_ms: t0, sensors: this.sensors, name: this.name });
    const ev = (t: number, code: number, arg = 0) => w.record(LR.EVENT, { t_ms: t, level: 0, code, arg });
    ev(t0, EventCode.ARMED);
    ev(t0 + 1500, EventCode.TAKEOFF_STARTED, hM * 100);
    let mah = 0;
    for (let i = 0; i <= durS * 50; i++) {
      const ts = i / 50, t = t0 + i * 20;
      const up = clamp((ts - 1.5) / 2, 0, 1), down = clamp((durS - 3 - ts) / 2, 0, 1);
      const h = hM * Math.min(up, down) + (up * down > 0.99 ? 0.03 * Math.sin(ts * 1.7) : 0);
      const inAir = h > 0.02;
      const roll = inAir ? 3 * Math.sin(ts * 0.9) : 0, pitch = inAir ? 2 * Math.sin(ts * 0.6 + 1) : 0;
      const q = eulerToQuat(roll * D2R, pitch * D2R, -(270 + 10 * Math.sin(ts * 0.2)) * D2R);
      w.record(LR.ATT, { t_ms: t, qw: q[0] * 32767, qx: q[1] * 32767, qy: q[2] * 32767, qz: q[3] * 32767, gx: roll * 4, gy: pitch * 4, gz: 2, az: 1000 + noise(15) });
      w.record(LR.VERT, { t_ms: t, h_mm: h * 1000, vz_mms: 0, h_sp_mm: inAir ? hM * 1000 : 0, thrust: inAir ? 128 : 25, tof_mm: h * 1000 + 12, flow_q: inAir ? 78 : 90, baro_pa: 100680, flags: 0x0b | (inAir ? 16 : 4) });
      if (i % 5 === 0 && this.sensors & SENSOR.ESC_TLM) this.logMotors(w, t, inAir ? 55 : 8);
      if (i % 5 === 0) {
        const cur = inAir ? 14 : 0.4;
        mah += (cur * 1000 * 0.1) / 3600;
        const cell = 4.15 - mah / PACK_MAH * 0.7 - cur * 0.003;
        w.record(LR.FLIGHT, { t_ms: t, armed: 1, mode: 3, autom: ts < 3.5 ? 1 : ts > durS - 3 ? 2 : 0, flags: inAir ? 1 : 2, thr: 0 });
        w.record(LR.EST, { t_ms: t, bx: 3, by: 2, bz: -5, att_unc_cdeg: 55, vib_mg: inAir ? 190 : 15, loop_hz: 960, jitter_us: 5, cpu_pct: 44, mag_interf_pct: 6 });
        w.record(LR.POWER, { t_ms: t, vbat_mv: cell * this.cells * 1000, current_ca: cur * 100, used_mah: mah, cell_mv: cell * 1000, cell_rest_mv: (cell + cur * 0.01) * 1000, pct: clamp(Math.round(((cell - 3.3) / 0.9) * 100), 0, 100), r_cell_mohm: 30, cells: this.cells | 0x80 });
      }
    }
    ev(t0 + (durS - 0.5) * 1000, EventCode.LANDED);
    ev(t0 + durS * 1000, EventCode.DISARMED);
    this.logSerial += w.bytes / 4096;
    return { id, t0Ms: t0, w, active: false };
  }

  /** Bytes the USB simulator has to deliver. */
  drainUsb(): Uint8Array[] {
    const o = this.usbOut;
    this.usbOut = [];
    return o;
  }

  private usbAcks = new Map<string, Uint8Array>();
  /** A CMD frame payload received on the (simulated) USB port: never a flight command (ADR 0009). */
  usbCommand(payload: Uint8Array) {
    if (payload.length < 2 || this.firmware.off) return;
    if (payload[0] === OP.FW_DATA) return this.firmware.block("usb", payload);
    const r = new Reader(payload);
    const op = r.u8_(), seq = r.u8_();
    if (op === OP.HEARTBEAT) return;
    if (op === OP.LOG_LIST || op === OP.LOG_READ || op === OP.LOG_ERASE) return this.logCommand("usb", op, seq, r);
    if (isFwOp(op)) {
      const [result, reason] = this.firmware.command("usb", op, r, this.armed, this.t);
      return this.logOut("usb", FT.ACK, M.encodeAck({ op, seq, result, reason }));
    }
    const key = `${op}:${seq}`, cached = this.usbAcks.get(key);      // a repetition is not executed twice
    if (cached) return void this.usbOut.push(cached);
    const [result, reason] = !linkCarries("usb", op) ? [op < OP.HEARTBEAT ? AckResult.UNSUPPORTED : AckResult.REJECTED, op < OP.HEARTBEAT ? Reason.NONE : Reason.NOT_OVER_USB]
      : this.firmware.blocks(op) ? [AckResult.REJECTED, Reason.FW_UPDATE] : this.exec(op, r);
    const ack = encodeFrame(FT.ACK, M.encodeAck({ op, seq, result, reason }));
    this.usbAcks.set(key, ack);
    if (this.usbAcks.size > 64) this.usbAcks.delete(this.usbAcks.keys().next().value!);
    this.usbOut.push(ack);
  }

  private logOut(port: LogPortKind, type: number, payload: Uint8Array) {
    (port === "usb" ? this.usbOut : this.out).push(encodeFrame(type, payload));
  }

  private logAck(port: LogPortKind, op: number, seq: number, result: number, reason = Reason.NONE) {
    const f = encodeFrame(FT.ACK, M.encodeAck({ op, seq, result, reason }));
    const key = `${port}:${op}:${seq}`;
    if (result !== AckResult.IN_PROGRESS) {
      this.logPending.delete(key);
      this.logAcks.set(key, f);
      if (this.logAcks.size > 32) this.logAcks.delete(this.logAcks.keys().next().value!);
    }
    (port === "usb" ? this.usbOut : this.out).push(f);
  }

  private entry(L: SimLog, index: number, count: number): M.LogEntryMsg {
    return { id: L.id, index, count, truncated: false, active: L.active, sectors: L.w.bytes / 4096, t0Ms: L.t0Ms, bytes: L.w.bytes };
  }

  /** LOG_LIST / LOG_READ / LOG_ERASE as log_task.c (BLE: last flight only, no erase). */
  private logCommand(port: LogPortKind, op: number, seq: number, r: Reader) {
    const key = `${port}:${op}:${seq}`;
    if (this.logPending.has(key)) return; // its answer is on the way
    const cached = this.logAcks.get(key);
    if (cached) return void (port === "usb" ? this.usbOut : this.out).push(cached);
    this.logCmdT = this.t;
    const ack = (res: number, why = Reason.NONE) => this.logAck(port, op, seq, res, why);
    // as log_task.c: the log being written is closed by a BLE LIST, a READ or an ERASE (after their checks)
    const lastLog = () => {
      this.closeLog();
      return this.logs.filter((l) => l.w.bytes > 0).at(-1);
    };
    switch (op) {
      case OP.LOG_LIST: {
        if (this.armed && port === "ble") return ack(AckResult.REJECTED, Reason.ARMED);
        const last = port === "ble" ? lastLog() : undefined;
        const list = port === "ble" ? (last ? [last] : []) : this.logs.filter((l) => l.w.bytes > 0);
        list.forEach((l, i) => this.logOut(port, FT.LOG_ENTRY, M.encodeLogEntry(this.entry(l, i, list.length))));
        return ack(AckResult.OK);
      }
      case OP.LOG_READ: {
        if (this.armed) return ack(AckResult.REJECTED, Reason.ARMED);
        if (this.logRd) return ack(AckResult.BUSY);
        if (!r.has(10)) return ack(AckResult.INVALID);
        const last = lastLog();
        const id = r.u16(), off = r.u32();
        let len = r.u32();
        if (port === "ble" && (!last || last.id !== id)) return ack(AckResult.REJECTED, Reason.OUT_OF_RANGE);
        const L = this.logs.find((l) => l.id === id);
        const size = L?.w.bytes ?? 0;
        if (!size || off > size) return ack(AckResult.INVALID, Reason.OUT_OF_RANGE);
        if (len === 0 || len > size - off) len = size - off;
        this.logPending.add(key);
        this.logRd = { port, seq, id, off, end: off + len };
        return;
      }
      case OP.LOG_ERASE: {
        if (port === "ble") return ack(AckResult.UNSUPPORTED);
        if (this.armed) return ack(AckResult.REJECTED, Reason.ARMED);
        if (!r.has(4) || WIPE_MAGIC.some((b) => r.u8_() !== b)) return ack(AckResult.INVALID);
        this.closeLog();
        this.logPending.add(key);
        ack(AckResult.IN_PROGRESS);
        this.logErase = { seq, until: this.t + 1.5 };
        return;
      }
    }
  }

  private stepLogRead() {
    if (this.logErase && this.t >= this.logErase.until) {
      this.logs = [];
      this.logAck("usb", OP.LOG_ERASE, this.logErase.seq, AckResult.OK);
      this.logErase = null;
    }
    const rd = this.logRd;
    if (!rd) return;
    if (this.armed) {
      this.logRd = null;
      return this.logAck(rd.port, OP.LOG_READ, rd.seq, AckResult.REJECTED, Reason.ARMED);
    }
    const L = this.logs.find((l) => l.id === rd.id);
    const data = L ? (L.cache ??= L.w.data()) : undefined;
    if (!data) {
      this.logRd = null;
      return this.logAck(rd.port, OP.LOG_READ, rd.seq, AckResult.REJECTED);
    }
    for (let k = 0; k < this.logFramesPerTick[rd.port] && rd.off < rd.end; k++) {
      const n = Math.min(M.LOG_DATA_MAX, rd.end - rd.off);
      this.logOut(rd.port, FT.LOG_DATA, M.encodeLogData({ id: rd.id, offset: rd.off, data: data.subarray(rd.off, rd.off + n) }));
      rd.off += n;
    }
    if (rd.off >= rd.end) {
      this.logRd = null;
      this.logAck(rd.port, OP.LOG_READ, rd.seq, AckResult.OK);
    }
  }

  checks(): M.ChecksMsg {
    const cell = this.vbat() / this.cells;
    const gnss = !!(this.sensors & SENSOR.GNSS);
    const items: M.CheckItem[] = [
      this.battMonitorLost ? { id: CheckId.BATTERY, state: CheckState.FAIL, value: 0 } : { id: CheckId.BATTERY, state: cell < this.p("battCrit") || this.battLevel >= BattWarn.CRITICAL ? CheckState.FAIL : cell < this.p("battWarn") || this.battLevel >= BattWarn.LOW ? CheckState.WARN : CheckState.OK, value: Math.round(cell * 1000) },
      { id: CheckId.IMU, state: CheckState.OK, value: 0 },
      { id: CheckId.COMPASS, state: this.compassCalibrated ? CheckState.OK : CheckState.WARN, value: this.compassCalibrated ? 4 : 18 },
      { id: CheckId.GNSS, state: gnss ? CheckState.OK : CheckState.NA, value: gnss ? 14 : 0 },
      { id: CheckId.HOME, state: gnss ? (this.homeSet ? CheckState.OK : CheckState.WARN) : CheckState.NA, value: 12 },
      { id: CheckId.FLOW, state: this.sensors & SENSOR.FLOW ? CheckState.OK : CheckState.NA, value: 82 },
      { id: CheckId.RADIO, state: !this.elrsLinked ? CheckState.NA : this.p("rcKillSw") ? CheckState.OK : CheckState.WARN, value: !this.elrsLinked ? 0 : this.p("rcKillSw") ? 100 : 0x100 | 100 },
      { id: CheckId.EKF, state: CheckState.OK, value: 0 },
      { id: CheckId.FAILSAFE, state: CheckState.OK, value: Math.round(this.p(gnss ? "gfMaxDist" : "gfMaxAlt")) },
      // 10 throttle low on the active input (§7.1), as checks.c: only RC younger than 0.5 s counts
      { id: CheckId.THROTTLE, state: this.appInput && this.t - this.rcT < 0.5 && this.rc.throttle > (this.mode === FlightMode.ALT_HOLD || this.mode === FlightMode.POS_HOLD ? 100 : -900) ? CheckState.FAIL : CheckState.OK, value: 0 },
      // value: low byte = calibrations required (bit = CalType - 1), high byte = recommended
      { id: CheckId.CALIBRATION, state: this.compassCalibrated ? CheckState.OK : CheckState.WARN, value: this.compassCalibrated ? 0 : (1 << (CalType.COMPASS - 1)) << 8 },
      { id: CheckId.USB, state: this.usbOpen ? CheckState.FAIL : CheckState.OK, value: this.usbOpen ? 1 : 0 },
      // 13 thrust margin (firmware >= 0.7): hover thrust, % of the highest at the present cell voltage; FAIL 0 = no frame profile (0.30)
      this.thrustCheck(cell),
    ];
    const ready = items.every((i) => i.state !== CheckState.FAIL);
    return { ready, items };
  }

  private thrustCheck(cell: number) {
    if (!frameReady(this.p("frame"), this.p("battCells"), cell)) return { id: CheckId.THRUST, state: CheckState.FAIL, value: 0 };
    if (this.layoutState()) return { id: CheckId.THRUST, state: CheckState.FAIL, value: this.layoutState() };
    const need = this.p("hoverThr") / thrustTop(this.p("motorMax"), this.p("thrCurve"), cell);
    return { id: CheckId.THRUST, state: need > 0.8 ? CheckState.WARN : CheckState.OK, value: Math.round(need * 100) };
  }
}

function popcount(x: number) {
  let n = 0;
  while (x) {
    n += x & 1;
    x >>= 1;
  }
  return n;
}

/** ZYX Euler (roll φ about x, pitch θ about y, yaw ψ about z) → quaternion [w x y z]. */
export function eulerToQuat(r: number, p: number, y: number): [number, number, number, number] {
  const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2), cy = Math.cos(y / 2), sy = Math.sin(y / 2);
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
}
