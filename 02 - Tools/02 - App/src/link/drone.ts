/**
 * Drone session: owns the transport, parses the stream, keeps the latest value
 * of every frame, sends commands and waits for their ACK.
 *
 * Rules shared with the firmware (HANDOVER_FW.md):
 *  - every command but RC/HEARTBEAT carries a sequence number and gets an ACK;
 *  - a command without ACK after 600 ms is re-sent with the SAME sequence
 *    number (max 2 retries): the firmware answers again without executing twice;
 *  - while connected the app always sends either RC (25 Hz, cockpit open) or
 *    HEARTBEAT (5 Hz): silence for > 1 s is the app-link failsafe;
 *  - both stop when the page does not draw (rcGate.ts): the failsafe must see that nobody is watching.
 */
import { StreamParser } from "../protocol/frame";
import { decodeFrame, quatToEuler, type AckMsg, type CapsMsg, type FlightMsg, type PowerMsg, type NavMsg, type MotorsMsg, type SystemMsg, type StatusMsg, type ChecksMsg, type CalibMsg, type EventMsg } from "../protocol/messages";
import { Cmd, type RcInput } from "../protocol/commands";
import { FT, OP, AckResult, SENSOR, PARAM_BY_ID, EventCode, Reason } from "../protocol/ids";
import type { Transport } from "./transport";
import { neutral, RcGate } from "./rcGate";
import { WriteLane } from "./writeLane";
import { appSettings } from "../settings/appSettings";

/** connected; lost = silence on an open link (it comes back by itself); reconnecting = the link closed, tried again
 *  for RECONNECT_MS; idle = no session (after a failed reconnection `dropped` says which drone was lost) */
export type LinkState = "idle" | "connecting" | "connected" | "lost" | "reconnecting";

/** A closed link (BLE disconnection) is opened again for this long before the session ends (owner: 5 s). */
export const RECONNECT_MS = 5000;
/** pause between two reconnection attempts */
export const RECONNECT_RETRY_MS = 1000;

export interface EventEntry extends EventMsg {
  at: number; // Date.now()
  id: number;
}

export interface Attitude {
  rollRight: number; // deg, + = right side down
  pitchUp: number; // deg, + = nose up
  yaw: number; // deg NWU, + = counter-clockwise
}

export interface DroneState {
  link: LinkState;
  deviceName: string;
  transport: Transport["kind"] | null;
  rssi: number | null;
  mtu: number | null;
  lastRx: number;
  rxBytesPerS: number;
  crcErrors: number;
  caps: CapsMsg | null;
  flight: FlightMsg | null;
  power: PowerMsg | null;
  nav: NavMsg | null;
  motors: MotorsMsg | null;
  system: SystemMsg | null;
  status: StatusMsg | null;
  checks: ChecksMsg | null;
  attitude: Attitude | null;
  calib: CalibMsg | null;
  params: Record<number, { value: number; dirty: boolean }>;
  events: EventEntry[];
  /** EVENT 33 (firmware 0.5.0): the battery task stopped, battery unknown, ARM refused. Cleared when POWER comes back. */
  battMonitorLostAt: number | null;
  /** history for the charts: one sample every 500 ms, last 2 min */
  history: { t: number; alt: number; vz: number; vbat: number; current: number }[];
  /** the link closed and did not come back within RECONNECT_MS: the app goes back to the connect screen */
  dropped: { name: string; at: number } | null;
}

const initial = (): DroneState => ({
  link: "idle", deviceName: "", transport: null, rssi: null, mtu: null, lastRx: 0, rxBytesPerS: 0, crcErrors: 0,
  caps: null, flight: null, power: null, nav: null, motors: null, system: null, status: null, checks: null,
  attitude: null, calib: null, params: {}, events: [], history: [], battMonitorLostAt: null, dropped: null,
});

const wait = (ms: number) => new Promise<void>((r) => setTimeout(r, ms));
function withTimeout<T>(p: Promise<T>, ms: number): Promise<T> {
  return new Promise<T>((resolve, reject) => {
    const tm = setTimeout(() => reject(new Error("timeout")), ms);
    p.then((v) => { clearTimeout(tm); resolve(v); }, (e) => { clearTimeout(tm); reject(e); });
  });
}

/** orders that start the motors, or keep them running */
const START_ORDERS = [OP.ARM, OP.TAKEOFF, OP.LAUNCH, OP.FLIP, OP.MOTOR_TEST] as const;
/** What a stop makes pointless: a late repetition would undo it (HOLD ends a landing, ARM starts the motors again).
 *  A DISARM leaves the others alone: in the air it is refused, and the RTH before it must still arrive. */
const UNDONE_BY: Readonly<Record<number, ReadonlySet<number>>> = {
  [OP.DISARM]: new Set(START_ORDERS),
  [OP.LAND]: new Set([...START_ORDERS, OP.RTH, OP.HOLD, OP.SET_MODE]),
  [OP.KILL]: new Set([...START_ORDERS, OP.RTH, OP.HOLD, OP.SET_MODE]),
};

/** superseded: taken back by the app, because the pilot asked for a LAND, a DISARM or a KILL after it */
export class CommandError extends Error {
  constructor(public result: number | "timeout" | "offline" | "superseded", public reason: number) {
    super(typeof result === "string" ? result : `result ${result}, reason ${reason}`);
  }
}

type Waiter = { resolve: (a: AckMsg) => void; reject: (e: CommandError) => void };

export class Drone {
  private s: DroneState = initial();
  private listeners = new Set<() => void>();
  private notifyQueued = false;
  private transport: Transport | null = null;
  /** the writes of the open link; null = no link to write to */
  private lane: WriteLane | null = null;
  /** the transport of the last session, for "Reconnect" without the device picker */
  private lastTransport: Transport | null = null;
  private parser = new StreamParser();
  private seq = 1;
  private waiters = new Map<string, Waiter>();
  private rc: RcInput | null = null;
  private timers: ReturnType<typeof setInterval>[] = [];
  private rxBytes = 0;
  private eventId = 0;
  private eventListeners = new Set<(e: EventEntry) => void>();
  private frameListeners = new Set<(type: number, payload: Uint8Array) => void>();

  /** gate: RC and HEARTBEAT only while the page draws. Without it (null) nothing is held back: a session without a
   *  page, as in the tests of the protocol. The app always has one (`drone` below). */
  constructor(readonly gate: RcGate | null = null) {}

  /* ---- store (useSyncExternalStore) ---- */
  subscribe = (fn: () => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };
  getSnapshot = () => this.s;
  onEvent(fn: (e: EventEntry) => void) {
    this.eventListeners.add(fn);
    return () => this.eventListeners.delete(fn);
  }

  /** Every received frame, raw (the flight-log client uses LOG_ENTRY, LOG_DATA and ACK). */
  onFrame(fn: (type: number, payload: Uint8Array) => void) {
    this.frameListeners.add(fn);
    return () => this.frameListeners.delete(fn);
  }

  private set(patch: Partial<DroneState>) {
    this.s = { ...this.s, ...patch };
    if (!this.notifyQueued) {
      this.notifyQueued = true;
      setTimeout(() => {
        this.notifyQueued = false;
        this.listeners.forEach((l) => l());
      }, 40); // ≤ 25 UI updates per second whatever the frame rate
    }
  }

  has(sensor: number) {
    return !!(this.s.caps && this.s.caps.sensors & sensor);
  }
  get hasGps() {
    return this.has(SENSOR.GNSS);
  }

  /* ---- connection ---- */
  async connect(t: Transport) {
    await this.disconnect();
    this.transport = t;
    this.lastTransport = t;
    this.parser = new StreamParser();
    this.s = { ...initial(), events: this.s.events };
    this.set({ link: "connecting", deviceName: t.deviceName, transport: t.kind });
    try {
      await this.openLink(t);
    } catch (e) {
      // the drone did not answer: back to idle, not stuck in "connecting" (bench report, #95)
      if (this.transport === t) {
        this.transport = null;
        this.set({ ...initial(), events: this.s.events });
      }
      throw e;
    }
    await this.startSession(t);
  }

  /** "Reconnect" after a dropped link: the same drone, no device picker. If the drone is not back yet, the
   *  attempt fails and "Reconnect to <name>" stays, so it can be pressed again. */
  async reconnect() {
    const t = this.lastTransport;
    if (!t) throw new CommandError("offline", 0);
    const dropped = this.s.dropped;
    try {
      await this.connect(t);
    } catch (e) {
      if (this.s.link === "idle" && dropped) this.set({ dropped });   // same `at`: no second "lost" toast
      throw e;
    }
  }

  private openLink(t: Transport) {
    return t.open((chunk) => this.transport === t && this.onData(chunk), () => this.onClosed(t));
  }

  private openLane(t: Transport) {
    this.closeLane();
    this.lane = new WriteLane((b, timeoutMs) => t.write(b, timeoutMs));
  }

  private closeLane() {
    this.lane?.close();
    this.lane = null;
  }

  /** link open: the session starts (or starts again after a reconnection) */
  private async startSession(t: Transport) {
    this.openLane(t);
    this.parser = new StreamParser();
    this.set({ link: "connected", lastRx: Date.now(), mtu: await t.mtu() });
    // ask for everything the screens need, then keep the link alive
    this.fire(Cmd.request(this.nextSeq(), FT.CAPS));
    this.fire(Cmd.request(this.nextSeq(), FT.CHECKS));
    this.fire(Cmd.paramList(this.nextSeq()));
    // wall clock for the flight log (LR_TIME); an older firmware answers UNSUPPORTED
    this.fire(Cmd.setTime(this.nextSeq(), Date.now(), -new Date().getTimezoneOffset()));
    this.setStateRate(appSettings.get().telemetryRate);
    this.timers.push(setInterval(() => this.keepAlive(), 40));
    this.timers.push(setInterval(() => this.housekeeping(), 500));
  }

  /** timers stopped, waiting writes dropped, commands waiting for an ACK refused (offline) */
  private stopSession() {
    this.closeLane();
    this.timers.forEach(clearInterval);
    this.timers = [];
    this.waiters.forEach((w) => w.reject(new CommandError("offline", 0)));
    this.waiters.clear();
  }

  async disconnect() {
    this.stopSession();
    const t = this.transport;
    this.transport = null;
    if (t) await t.close();
    if (this.s.link !== "idle") this.set({ ...initial(), events: this.s.events });
  }

  /**
   * The transport closed (BLE disconnection, cable unplugged). It used to leave the session in "lost" with the old
   * data, the timers running and the commands waiting: the drone looked connected (bench report). Now the session
   * stops at once; a BLE link is opened again for RECONNECT_MS (the drone keeps its failsafe meanwhile, the cockpit
   * stays); if it does not come back, the session ends and `dropped` sends the app to the connect screen.
   */
  private onClosed(t: Transport) {
    if (t !== this.transport || this.s.link === "reconnecting") return;     // an old transport, or already on it
    this.stopSession();
    if (t.kind === "usb") { void this.drop(); return; }
    this.set({ link: "reconnecting" });
    void this.reconnectLoop(t);
  }

  private async reconnectLoop(t: Transport) {
    const t0 = Date.now();
    while (this.transport === t) {
      const left = RECONNECT_MS - (Date.now() - t0);
      if (left <= 0) break;
      try {
        await withTimeout(this.openLink(t), left);
        if (this.transport !== t) return;                      // the user disconnected meanwhile
        await this.startSession(t);
        return;
      } catch {
        await wait(Math.min(RECONNECT_RETRY_MS, Math.max(0, RECONNECT_MS - (Date.now() - t0))));
      }
    }
    if (this.transport === t) await this.drop();
  }

  /** the link did not come back: end of the session, and say which drone was lost */
  private async drop() {
    const name = this.s.caps?.name || this.s.deviceName;
    await this.disconnect();
    this.set({ dropped: { name, at: Date.now() } });
  }

  /* ---- receive ---- */
  private onData(chunk: Uint8Array) {
    this.rxBytes += chunk.length;
    const now = Date.now();
    const patch: Partial<DroneState> = { lastRx: now };
    if (this.s.link === "lost") patch.link = "connected";
    for (const f of this.parser.push(chunk)) {
      if (this.frameListeners.size) this.frameListeners.forEach((l) => l(f.type, f.payload));
      const d = decodeFrame(f.type, f.payload);
      if (!d) continue;
      switch (d.type) {
        case FT.STATE: {
          const e = quatToEuler(d.msg.q);
          patch.attitude = { rollRight: e.roll, pitchUp: -e.pitch, yaw: e.yaw };
          break;
        }
        case FT.STATUS: patch.status = d.msg; break;
        case FT.CAPS: patch.caps = d.msg; break;
        case FT.FLIGHT: patch.flight = d.msg; break;
        case FT.POWER:
          patch.power = d.msg;
          if (this.s.battMonitorLostAt && now - this.s.battMonitorLostAt > 3000) patch.battMonitorLostAt = null;
          break;
        case FT.NAV: patch.nav = d.msg; break;
        case FT.MOTORS: patch.motors = d.msg; break;
        case FT.SYSTEM: patch.system = d.msg; break;
        case FT.CHECKS: patch.checks = d.msg; break;
        case FT.CALIB: patch.calib = d.msg; break;
        case FT.PARAM:
          patch.params = { ...(patch.params ?? this.s.params), [d.msg.id]: { value: d.msg.value, dirty: !!(d.msg.flags & 1) } };
          break;
        case FT.EVENT: {
          const e: EventEntry = { ...d.msg, at: now, id: ++this.eventId };
          if (e.code === EventCode.BATTERY_MONITOR_LOST) patch.battMonitorLostAt = now;
          // the firmware repeats important events 3 times: keep one
          const dup = this.s.events.find((x) => x.code === e.code && x.arg === e.arg && now - x.at < 600);
          if (!dup) {
            patch.events = [e, ...(patch.events ?? this.s.events)].slice(0, 100);
            this.eventListeners.forEach((l) => l(e));
          }
          break;
        }
        case FT.ACK: {
          const w = this.waiters.get(`${d.msg.op}:${d.msg.seq}`);
          if (w) {
            this.waiters.delete(`${d.msg.op}:${d.msg.seq}`);
            if (d.msg.result === AckResult.OK || d.msg.result === AckResult.IN_PROGRESS) w.resolve(d.msg);
            else w.reject(new CommandError(d.msg.result, d.msg.reason));
          }
          break;
        }
      }
    }
    patch.crcErrors = this.parser.crcErrors;
    this.set(patch);
  }

  private housekeeping() {
    const now = Date.now();
    const p: Partial<DroneState> = { rxBytesPerS: this.rxBytes * 2 };
    this.rxBytes = 0;
    if (this.s.link === "connected" && now - this.s.lastRx > 1500) p.link = "lost";
    if (this.s.flight && this.s.power) {
      const h = [...this.s.history, { t: now, alt: this.s.flight.altRelM, vz: this.s.flight.vzMs, vbat: this.s.power.vbatV, current: this.s.power.currentA }];
      p.history = h.filter((x) => now - x.t <= 120_000);
    }
    this.set(p);
    this.transport?.rssi().then((r) => r !== null && this.set({ rssi: r }));
  }

  /* ---- send ---- */
  /** a link to write to: not idle, not being reopened */
  private online() {
    return !!this.transport && this.s.link !== "idle" && this.s.link !== "reconnecting";
  }

  private nextSeq() {
    this.seq = (this.seq % 255) + 1;
    return this.seq;
  }

  private fire(bytes: Uint8Array) {
    this.lane?.push(bytes);
  }

  /** Takes back the orders that a stop makes pointless: no repetition, and out of the lane if they still wait there. */
  private supersede(ops: ReadonlySet<number>) {
    this.lane?.withdraw(ops);
    for (const [key, w] of [...this.waiters]) {
      if (!ops.has(Number(key.split(":")[0]))) continue;
      this.waiters.delete(key);
      w.reject(new CommandError("superseded", 0));
    }
  }

  private tick = 0;
  private keepAlive() {
    if (!this.transport || this.s.link === "idle" || this.s.link === "reconnecting") return;
    this.tick++;
    if (this.rc) {
      const rc = this.gate ? this.gate.rc() : this.rc;
      if (rc) this.fire(Cmd.rc(0, rc)); // every 40 ms = 25 Hz; held back: silence, not a HEARTBEAT
    } else if (this.tick % 5 === 0 && (!this.gate || this.gate.open)) this.fire(Cmd.heartbeat(0)); // 5 Hz
  }

  /** STATE (attitude) rate over BLE, through the phase-2 decimation command (no ACK). */
  setStateRate(hz: number) {
    this.fire(Cmd.stateDecim(Math.round(240 / Math.max(1, hz))));
  }

  /** Cockpit open: the sticks as just read, at every drawn frame. null = stop (heartbeat only).
   *  neutralThr: see RcGate.read(). */
  setRc(rc: RcInput | null, neutralThr = 0) {
    this.rc = rc;
    this.gate?.read(rc, neutralThr);
  }

  /** The pilot lost the grip (onGripLoss): neutral from the next RC frame on, without waiting for a drawn frame. */
  restRc(neutralThr: number) {
    if (this.rc) this.rc = neutral(neutralThr);
    this.gate?.rest(neutralThr);
  }

  /** Writes a command without waiting for its ACK (the caller listens with onFrame). Returns the seq used. */
  sendRaw(build: (seq: number) => Uint8Array): number {
    if (!this.online()) throw new CommandError("offline", 0);
    const seq = this.nextSeq();
    this.fire(build(seq));
    return seq;
  }

  /** Sends a command and resolves with its ACK. `build` receives the sequence number. */
  send(build: (seq: number) => Uint8Array): Promise<AckMsg> {
    if (!this.online()) return Promise.reject(new CommandError("offline", 0));
    const seq = this.nextSeq();
    const bytes = build(seq);
    const key = `${bytes[0]}:${seq}`;
    const undone = UNDONE_BY[bytes[0]];
    if (undone) this.supersede(undone);
    return new Promise<AckMsg>((resolve, reject) => {
      let tries = 0;
      const attempt = () => {
        if (!this.waiters.has(key)) return;
        if (tries++ > 2) {
          this.waiters.delete(key);
          return reject(new CommandError("timeout", 0));
        }
        this.fire(bytes);
        setTimeout(attempt, 600);
      };
      this.waiters.set(key, { resolve, reject });
      attempt();
    });
  }

  /* ---- convenience ---- */
  arm = () => this.send((s) => Cmd.arm(s));
  launch = () => this.send((s) => Cmd.launch(s));
  flip = (axis: number) => this.send((s) => Cmd.flip(s, axis));
  disarm = () => this.send((s) => Cmd.disarm(s));
  takeoff = (altM: number) => this.send((s) => Cmd.takeoff(s, altM));
  land = () => this.send((s) => Cmd.land(s));
  rth = () => this.send((s) => Cmd.rth(s));
  hold = () => this.send((s) => Cmd.hold(s));
  kill = () => this.send((s) => Cmd.kill(s));
  setMode = (m: number) => this.send((s) => Cmd.setMode(s, m));
  setParam = (key: string, v: number) => {
    const def = Object.values(PARAM_BY_ID).find((p) => p.key === key);
    if (!def) return Promise.reject(new CommandError(AckResult.INVALID, 0));
    return this.send((s) => Cmd.paramSet(s, def.id, v));
  };
  saveParams = () => this.send((s) => Cmd.paramSave(s));
  paramDefaults = () => this.send((s) => Cmd.paramDefaults(s));
  calStart = (type: number, option = 0) => this.send((s) => Cmd.calStart(s, type, option));
  calCapture = () => this.send((s) => Cmd.calCapture(s));
  /** CAL_ABORT. The firmware sends no CALIB frame once it is back to IDLE, so the last frame (DONE) would stay on
   * screen and "Discard" would look dead: the wizard state is cleared here, on the ACK (or when the drone says no
   * calibration is running any more). */
  calAbort = () =>
    this.send((s) => Cmd.calAbort(s)).then(
      () => { this.set({ calib: null }); },
      (e: unknown) => { if (e instanceof CommandError && e.reason === Reason.NOT_CALIBRATING) this.set({ calib: null }); },
    );
  calSave = () => this.send((s) => Cmd.calSave(s));
  calRestore = (type: number) => this.send((s) => Cmd.calRestore(s, type));
  calSetRef = (type: number, idx: number, v: number) => this.send((s) => Cmd.calSetRef(s, type, idx, v));
  motorTest = (m: number, pct = 8, ms = 2000) => this.send((s) => Cmd.motorTest(s, m, pct, ms));
  motorReverse = (m: number) => this.send((s) => Cmd.motorReverse(s, m));
  setName = (n: string) => this.send((s) => Cmd.setName(s, n));

  /** Value of a drone parameter: last value received, else the default. */
  param(key: string): number {
    const def = Object.values(PARAM_BY_ID).find((p) => p.key === key)!;
    return this.s.params[def.id]?.value ?? def.def;
  }

  /** For tests: raw access to OP constants of pending waiters. */
  get pending() {
    return [...this.waiters.keys()].map((k) => Number(k.split(":")[0])).filter((op) => op !== OP.HEARTBEAT);
  }
}

export const drone = new Drone(new RcGate());
