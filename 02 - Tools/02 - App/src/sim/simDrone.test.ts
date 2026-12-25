import { describe, expect, it } from "vitest";
import { SimDrone } from "./simDrone";
import { Cmd } from "../protocol/commands";
import { Reader } from "../protocol/frame";
import { ARM_MAGIC, AckResult, AutoAction, CalState, CalType, EventCode, FlightMode, OP, PARAM_BY_KEY, Reason, SENSOR } from "../protocol/ids";
import { FlightArea, indoorRules } from "../link/indoorRules";

/** private state of the simulator, read by the tests */
type Peek = { auto: number; armed: boolean; inAir: boolean; alt: number; vz: number; vN: number; vE: number; pitch: number; roll: number; heading: number; mode: number };

/** runs the simulator for `s` seconds with the given sticks (RC at 25 Hz, as the cockpit) */
function fly(d: SimDrone, s: number, rc: { throttle: number; yaw?: number; pitch?: number; roll?: number }) {
  const dt = 0.01;
  for (let k = 0; k < s / dt; k++) {
    if (k % 4 === 0) d.command(Cmd.rc(0, { throttle: rc.throttle, yaw: rc.yaw ?? 0, pitch: rc.pitch ?? 0, roll: rc.roll ?? 0, buttons: 0 }));
    d.tick(dt);
    d.drain();
  }
}

/** the small drone flown outdoors: the indoor rules refuse ACRO, launch and flip */
function outdoorArea(d: SimDrone) {
  d.command(Cmd.paramSet(200, PARAM_BY_KEY.flightArea.id, FlightArea.OUTDOOR));
}

function armIn(mode: number) {
  const d = new SimDrone("indoor");
  d.onSubscribe();
  outdoorArea(d);
  let seq = 1;
  d.command(Cmd.setMode(seq++, mode));
  fly(d, 0.2, { throttle: -1000 });
  d.command(Cmd.arm(seq++));
  const p = d as unknown as Peek;
  expect(p.mode).toBe(mode);
  expect(p.armed).toBe(true);
  return { d, p };
}

describe("simulator: manual collective in ANGLE and ACRO", () => {
  it("ANGLE: lifts off with the throttle, hovers at centre stick, flies forward, lands and disarms", () => {
    const { d, p } = armIn(FlightMode.ANGLE);
    fly(d, 1, { throttle: -1000 });
    expect(p.inAir).toBe(false);                         // idle on the ground

    fly(d, 1.2, { throttle: 400 });                      // above hover: climbs
    expect(p.inAir).toBe(true);
    expect(p.alt).toBeGreaterThan(0.3);

    const h0 = p.alt;
    fly(d, 4, { throttle: 0 });                          // centre = hover: the climb dies out by the drag, no ceiling at 2.5 m outdoors
    expect(Math.abs(p.vz)).toBeLessThan(0.3);
    expect(p.alt).toBeGreaterThan(h0);

    fly(d, 1, { throttle: 0, pitch: 500 });              // half stick forward: half of maxTilt, nose down
    expect(p.pitch).toBeGreaterThan(10);
    expect(p.pitch).toBeLessThanOrEqual(15.01);
    const vFwd = p.vN * Math.cos(p.heading * Math.PI / 180) + p.vE * Math.sin(p.heading * Math.PI / 180);
    expect(vFwd).toBeGreaterThan(1);

    fly(d, 1, { throttle: 0 });                          // stick released: level again
    expect(Math.abs(p.pitch)).toBeLessThan(2);

    fly(d, 6, { throttle: -1000 });                      // bottom: falls, touches down, auto-disarm (2 s)
    expect(p.inAir).toBe(false);
    expect(p.armed).toBe(false);
  });

  it("ACRO: sticks command a rate, the attitude stays when they are released", () => {
    const { d, p } = armIn(FlightMode.ACRO);
    fly(d, 1.2, { throttle: 400 });
    expect(p.inAir).toBe(true);
    fly(d, 0.05, { throttle: 300, roll: 100 });          // 10 % roll stick: 48 deg/s
    const r1 = p.roll;
    expect(r1).toBeGreaterThan(1);
    fly(d, 0.5, { throttle: 300 });                      // released: no self-levelling in ACRO
    expect(p.roll).toBeCloseTo(r1, 5);
  });

  it("a stale RC on the ground never lifts the drone off (slide-to-arm after the cockpit was left with the stick up)", () => {
    const d = new SimDrone("indoor");
    d.onSubscribe();
    const p = d as unknown as Peek;
    d.command(Cmd.setMode(1, FlightMode.ANGLE));
    fly(d, 0.2, { throttle: 800 });                      // cockpit closed with the throttle high
    const beat = (s: number) => { for (let k = 0; k < s / 0.01; k++) { if (k % 20 === 0) d.command(Cmd.heartbeat(0)); d.tick(0.01); d.drain(); } };
    beat(1);                                             // RC older than 0.5 s: the throttle rule does not apply
    d.command(Cmd.arm(2));
    expect(p.armed).toBe(true);
    beat(2);
    expect(p.inAir).toBe(false);
  });

  it("HOLD in ANGLE is not cancelled by a collective off the centre; a 30 % throttle change cancels it", () => {
    const { d, p } = armIn(FlightMode.ANGLE);
    fly(d, 1.5, { throttle: 300 });
    expect(p.inAir).toBe(true);
    d.command(Cmd.hold(9));
    fly(d, 1, { throttle: 300 });
    expect(p.auto).toBe(AutoAction.HOLD);
    fly(d, 0.3, { throttle: 700 });
    expect(p.auto).toBe(AutoAction.NONE);
  });

  it("after a LAND in ANGLE the motors stay at idle: a stick above the centre does not lift off again", () => {
    const { d, p } = armIn(FlightMode.ANGLE);
    fly(d, 1.5, { throttle: 300 });
    d.command(Cmd.land(9));
    fly(d, 15, { throttle: 300 });                       // stick left above hover during and after the landing
    expect(p.inAir).toBe(false);
    expect(p.alt).toBe(0);
    expect(p.armed).toBe(false);                         // auto-disarm, no second lift-off
  });
});


describe("simulator: hand launch (ADR 0011)", () => {
  it("LAUNCH: armed with the motors stopped in the hand, then tossed: in the air, height held", () => {
    const d = new SimDrone("indoor");
    d.onSubscribe();
    outdoorArea(d);
    fly(d, 0.2, { throttle: -1000 });
    d.command(Cmd.launch(1));
    const p = d as unknown as Peek;
    expect(p.armed).toBe(true);
    expect(p.auto).toBe(AutoAction.LAUNCH);
    fly(d, 2, { throttle: 0 });
    expect(p.inAir).toBe(false);                          // still in the hand
    fly(d, 1.5, { throttle: 0 });                         // the simulator tosses it after 3 s
    expect(p.inAir).toBe(true);
    expect(p.auto).toBe(AutoAction.NONE);
    expect([FlightMode.ALT_HOLD, FlightMode.POS_HOLD]).toContain(p.mode);
    const h0 = p.alt;
    fly(d, 2, { throttle: 0 });
    expect(Math.abs(p.alt - h0)).toBeLessThan(0.3);       // holds the height reached
  });
});

describe("simulator: autonomous flip (ADR 0012)", () => {
  it("FLIP: refused on the ground and too low; in the air one turn, then back to the hold", () => {
    const d = new SimDrone("indoor");
    d.onSubscribe();
    outdoorArea(d);
    let seq = 1;
    fly(d, 0.2, { throttle: -1000 });
    d.command(Cmd.arm(seq++));
    const p = d as unknown as Peek;
    d.command(Cmd.flip(seq++, 0));
    expect(p.auto).toBe(AutoAction.NONE);                 // on the ground: refused
    d.command(Cmd.takeoff(seq++, 1));
    fly(d, 4, { throttle: 0 });
    d.command(Cmd.flip(seq++, 0));
    expect(p.auto).toBe(AutoAction.NONE);                 // 1 m: below flipMinH (2 m)
    d.command(Cmd.takeoff(seq++, 3));                      // ignored in the air: climb with the stick instead
    fly(d, 2, { throttle: 800 });
    fly(d, 2, { throttle: 0 });
    expect(p.alt).toBeGreaterThan(2);
    d.command(Cmd.flip(seq++, 2));
    expect(p.auto).toBe(AutoAction.FLIP);
    fly(d, 0.35, { throttle: 0 });
    expect(Math.abs(p.pitch)).toBeGreaterThan(30);         // rotating
    fly(d, 1, { throttle: 0 });
    expect(p.auto).toBe(AutoAction.NONE);
    expect(Math.abs(p.pitch)).toBeLessThan(5);
  });
});

describe("simulator: automatic disarm on the ground, as fc_core.c", () => {
  it("no take-off within 10 s", () => {
    const { d, p } = armIn(FlightMode.ANGLE);
    fly(d, 9.5, { throttle: -1000 });
    expect(p.armed).toBe(true);
    fly(d, 1, { throttle: -1000 });
    expect(p.armed).toBe(false);
  });
  it("app silent for 3 s", () => {
    const { d, p } = armIn(FlightMode.ANGLE);
    for (let k = 0; k < 250; k++) { d.tick(0.01); d.drain(); }
    expect(p.armed).toBe(true);
    for (let k = 0; k < 100; k++) { d.tick(0.01); d.drain(); }
    expect(p.armed).toBe(false);
  });
});

describe("simulator: a failed calibration blocks nothing, as calib_mgr.c", () => {
  it("Retry after FAILED starts again; arming is not refused with CALIBRATING", () => {
    const d = new SimDrone("indoor");
    d.onSubscribe();
    type CalPeek = { cal: { state: number } | null; calStart(type: number, option: number): [number, number] };
    const p = d as unknown as CalPeek;
    expect(p.calStart(CalType.GYRO, 0)[0]).toBe(AckResult.OK);
    expect(p.calStart(CalType.GYRO, 0)).toEqual([AckResult.BUSY, Reason.CALIBRATING]);   // running: busy
    p.cal!.state = CalState.FAILED;                                                     // e.g. moved during the gyro
    expect(p.calStart(CalType.GYRO, 0)[0]).toBe(AckResult.OK);                          // "Retry"
  });
});

describe("simulator: indoor rules, as indoor_rules.c", () => {
  type Priv = Peek & { sensors: number; exec(op: number, r: Reader): [number, number] };
  const start = (area: number) => {
    const d = new SimDrone("indoor");
    d.onSubscribe();
    d.command(Cmd.paramSet(1, PARAM_BY_KEY.flightArea.id, area));
    fly(d, 0.2, { throttle: -1000 });
    return { d, p: d as unknown as Priv };
  };
  const run = (p: Priv, op: number, ...bytes: number[]) => p.exec(op, new Reader(Uint8Array.from(bytes)));

  it("auto: indoor without a GNSS board", () => {
    expect(indoorRules(FlightArea.AUTO, SENSOR.TOF)).toBe(true);
    expect(indoorRules(FlightArea.AUTO, SENSOR.GNSS)).toBe(false);
    expect(indoorRules(FlightArea.INDOOR, SENSOR.GNSS)).toBe(true);
    expect(indoorRules(FlightArea.OUTDOOR, SENSOR.TOF)).toBe(false);
  });
  it("ACRO and LAUNCH refused; ARM accepted with the ToF, refused without", () => {
    const { p } = start(FlightArea.AUTO);
    expect(run(p, OP.SET_MODE, FlightMode.ACRO)).toEqual([AckResult.REJECTED, Reason.INDOOR]);
    expect(run(p, OP.LAUNCH, ...ARM_MAGIC)).toEqual([AckResult.REJECTED, Reason.INDOOR]);
    const all = p.sensors;
    p.sensors = all & ~SENSOR.TOF;
    expect(run(p, OP.ARM, ...ARM_MAGIC)).toEqual([AckResult.REJECTED, Reason.NO_TOF]);
    p.sensors = all;
    expect(run(p, OP.ARM, ...ARM_MAGIC)[0]).toBe(AckResult.OK);
  });
  it("the sticks ask at most 30 deg in a room, whatever maxTilt says", () => {
    const pitchAt = (area: number) => {
      const { d, p } = start(area);
      d.command(Cmd.paramSet(4, PARAM_BY_KEY.maxTilt.id, 45));
      run(p, OP.SET_MODE, FlightMode.ANGLE);
      d.command(Cmd.arm(5));
      fly(d, 1.2, { throttle: 400 });
      fly(d, 1, { throttle: 0, pitch: 1000 });
      return p.pitch;
    };
    expect(pitchAt(FlightArea.INDOOR)).toBeCloseTo(30, 0);
    expect(pitchAt(FlightArea.OUTDOOR)).toBeCloseTo(45, 0);
  });
  it.each([
    ["indoor", FlightArea.AUTO, 2, 2.5, 1], ["indoor", FlightArea.INDOOR, 2, 2.5, 1], ["indoor", FlightArea.OUTDOOR, 5, 6, 0],
    ["outdoor", FlightArea.AUTO, 5, 6, 0], ["outdoor", FlightArea.INDOOR, 2, 2.5, 1],
  ] as const)("%s model, flightArea %i: %i m/s at most, ceiling %f m", (model, area, speed, ceiling, kind) => {
    const d = new SimDrone(model), p = d as unknown as Priv & { event(level: number, code: number, text: string, arg?: number): void };
    const breaches: number[] = [], event = p.event;
    p.event = (l, c, x, arg) => { if (c === EventCode.GEOFENCE_BREACH) breaches.push(arg ?? 0); event.call(p, l, c, x, arg); };
    d.onSubscribe();
    ([["flightArea", area], ["maxHSpeed", 5], ["gfMaxAlt", 6], ["gfCeiling", 2.5], ["gfMaxDist", 500]] as const)
      .forEach(([k, v], i) => d.command(Cmd.paramSet(i + 1, PARAM_BY_KEY[k].id, v)));
    fly(d, 0.2, { throttle: -1000 });
    d.command(Cmd.arm(10));
    d.command(Cmd.takeoff(11, 1));
    fly(d, 5, { throttle: 0 });
    let fastest = 0;
    for (let i = 0; i < 60; i++) { fly(d, 0.1, { throttle: 0, pitch: 1000 }); fastest = Math.max(fastest, Math.hypot(p.vN, p.vE)); }
    expect(fastest).toBeGreaterThan(speed - 0.3);
    expect(fastest).toBeLessThan(speed + 0.5);             // the wind of the simulator
    fly(d, 12, { throttle: 1000 });
    expect(p.alt).toBeGreaterThan(ceiling - 0.2);
    expect(p.alt).toBeLessThan(ceiling + 0.8);             // the simulator stops the climb late and stays there
    run(p, OP.SET_MODE, FlightMode.ANGLE);                 // manual collective: EVENT 23 says which limit
    fly(d, 1, { throttle: -300 });
    fly(d, 3, { throttle: 600 });
    expect(breaches.at(-1)).toBe(kind);
  });
  it("1 s of silence lands by the area too: a drone without GPS set to outdoor follows fsAppShort", () => {
    const after = (area: number) => {
      const { d, p } = start(area);
      d.command(Cmd.arm(2));
      d.command(Cmd.takeoff(3, 1));
      fly(d, 5, { throttle: 0 });
      for (let i = 0; i < 75; i++) d.tick(0.02);
      return p.auto;
    };
    expect(after(FlightArea.INDOOR)).toBe(AutoAction.LAND);
    expect(after(FlightArea.OUTDOOR)).toBe(AutoAction.HOLD);
  });
  it("armed: the setting changed in flight does not count until the disarm", () => {
    const { d, p } = start(FlightArea.INDOOR);
    d.command(Cmd.arm(2));
    expect(p.armed).toBe(true);
    d.command(Cmd.paramSet(3, PARAM_BY_KEY.flightArea.id, FlightArea.OUTDOOR));
    expect(run(p, OP.FLIP, 0)).toEqual([AckResult.REJECTED, Reason.INDOOR]);
    expect(run(p, OP.SET_MODE, FlightMode.ACRO)).toEqual([AckResult.REJECTED, Reason.INDOOR]);
    expect(run(p, OP.DISARM)[0]).toBe(AckResult.OK);
    expect(run(p, OP.SET_MODE, FlightMode.ACRO)[0]).toBe(AckResult.OK);
  });
});
