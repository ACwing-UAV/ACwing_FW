import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { crc8, decodeLog, g6, LogWriter, LR, SECTOR, summarize, toCsv } from "./format";

const DIR = join(__dirname, "testdata");
const sample = () => new Uint8Array(readFileSync(join(DIR, "flightlog_sample.bin")));

describe("flight log format 1", () => {
  it("CRC-8/SMBUS check value", () => {
    expect(crc8(new TextEncoder().encode("123456789"))).toBe(0xf4);
  });

  it("decodes the firmware's test vector (HANDOVER_APP §6)", () => {
    const L = decodeLog(sample());
    expect(L.sectors).toBe(6);
    expect(L.bad).toBe(0);
    expect(L.unknown).toBe(0);
    expect(L.info).toMatchObject({ fw: "0.5.0", hwRev: "N", format: 1 });
    expect(L.att.n).toBe(350);
    expect(L.vert.n).toBe(350);
    for (let i = 1; i < L.att.n; i++) expect(L.att.t[i] - L.att.t[i - 1]).toBeCloseTo(0.02, 6);
    expect(L.flight.n).toBe(70);
    expect(L.power.n).toBe(70);
    expect(L.power.vbat.every((v) => Math.abs(v - 3.9) < 1e-9)).toBe(true);
    expect(L.power.cells.every((c) => c === 1)).toBe(true);
    expect(L.power.present.every((p) => p === 1)).toBe(true);
    expect(L.event.name).toEqual(["ARMED", "DISARMED"]);
    expect(L.vert.tof.every((x) => Number.isNaN(x))).toBe(true);
    expect(L.drop.n).toBe(0);
    // LR_TIME: the firmware test sets 1793000000.250 UTC, +60 min, at uptime 11.001 s
    expect(L.time.n).toBe(1);
    expect(L.time.t[0] * 1000).toBeCloseTo(L.info!.t0Ms, 6);
    expect(L.wallclock).toEqual({ offsetMs: 1793000000250 - 11001, tzMin: 60 });
  });

  it("motors: the record of the firmware, and the same CSV as the Python tools", () => {
    const L = decodeLog(new Uint8Array(readFileSync(join(DIR, "motorlog_sample.bin")))), M = L.motor;
    expect([L.bad, L.unknown, M.n]).toEqual([0, 0, 400]);
    expect(M.rpm[0][0]).toBeCloseTo(100000 / 7, 6);
    expect([M.rpm[2][205], M.rpm[2][210], M.rpm[6][0], M.temp[0][0], M.temp[7][0], M.pct[5][0]]).toEqual([0, NaN, NaN, -5, NaN, 45]);
    expect([M.suspect[199], M.suspect[200], M.lost[209], M.lost[210]]).toEqual([0, 4, 0, 4]);
    expect(M.missing[0][399]).toBeCloseTo(-0.25, 9);
    expect(toCsv(L, "motorlog_sample")["motorlog_sample_motor.csv"]).toBe(readFileSync(join(DIR, "motorlog_sample_motor.csv"), "utf8"));
  });

  it("position: the record of the firmware, and the same CSV as the Python tools", () => {
    const L = decodeLog(new Uint8Array(readFileSync(join(DIR, "navlog_sample.bin")))), N = L.nav;
    expect([L.bad, L.unknown, N.n]).toEqual([0, 0, 300]);
    expect(N.origin[0][0]).toBeCloseTo(41.9000123, 9);
    expect([N.usable[214], N.usable[215], N.headingWrong[249], N.headingWrong[250], N.refused[299]]).toEqual([1, 0, 0, 1, 2]);
    expect(toCsv(L, "navlog_sample")["navlog_sample_nav.csv"]).toBe(readFileSync(join(DIR, "navlog_sample_nav.csv"), "utf8"));
  });

  it("temperatures: the record of the firmware, and the same CSV as the Python tools", () => {
    const L = decodeLog(new Uint8Array(readFileSync(join(DIR, "templog_sample.bin")))), T = L.temp;
    expect([L.bad, L.unknown, T.n]).toEqual([0, 0, 600]);
    expect([T.imu[0][0], T.baro[0], T.rawPa[0], T.corrPa[0]]).toEqual([29, 25, 100000, 0]);
    expect([Number.isNaN(T.imu[1][499]), Number.isNaN(T.imu[1][500])]).toEqual([false, true]);
    expect(toCsv(L, "templog_sample")["templog_sample_temp.csv"]).toBe(readFileSync(join(DIR, "templog_sample_temp.csv"), "utf8"));
  });

  it("a damaged record skips only the rest of its sector, a damaged header only its sector", () => {
    const d = sample();
    d[SECTOR + 100] ^= 0x55;
    d[3 * SECTOR + 2] ^= 0x01;
    const L = decodeLog(d), L0 = decodeLog(sample());
    expect(L.bad).toBe(2);
    expect(L.sectors).toBe(L0.sectors - 1);
    expect(L.att.n).toBeGreaterThan(0);
    expect(L.att.n).toBeLessThan(L0.att.n);
    for (let i = 1; i < L.att.n; i++) expect(L.att.t[i]).toBeGreaterThan(L.att.t[i - 1]);
  });

  it("unknown record types are skipped and counted", () => {
    const w = new LogWriter(9, 1000);
    w.record(LR.INFO, { fw0: 0, fw1: 9, fw2: 1, hw_rev: 65, format: 1, t0_ms: 1000, name: "X" });
    w.append(0x55, new Uint8Array([1, 2, 3]));
    w.record(LR.EVENT, { t_ms: 1200, level: 0, code: 1, arg: 0 });
    const L = decodeLog(w.data());
    expect(L.unknown).toBe(1);
    expect(L.event.n).toBe(1);
    expect(L.info?.fw).toBe("0.9.1");
  });

  it("CSV export is byte-identical to the Python tools (save_csv)", () => {
    const L = decodeLog(sample());
    const csv = toCsv(L, "flightlog_sample");
    expect(Object.keys(csv).sort()).toEqual(["att", "event", "flight", "power", "vert"].map((n) => `flightlog_sample_${n}.csv`).sort());
    for (const [file, text] of Object.entries(csv)) expect(text).toBe(readFileSync(join(DIR, file), "utf8"));
  });

  it("%.6g formatting", () => {
    expect([0.02, 1, 101000, 1234567, 0.0000123, -0.5, 3.9, 12.004, NaN, 1e21].map(g6)).toEqual(
      ["0.02", "1", "101000", "1.23457e+06", "1.23e-05", "-0.5", "3.9", "12.004", "nan", "1e+21"],
    );
  });

  it("writer → decoder round trip across several sectors", () => {
    const w = new LogWriter(4, 5000);
    w.record(LR.INFO, { fw0: 0, fw1: 5, fw2: 0, hw_rev: 83, format: 1, t0_ms: 5000, sensors: 0x61, name: "ACwing Indoor" });
    for (let i = 0; i < 600; i++) {
      w.record(LR.ATT, { t_ms: 5000 + i * 20, qw: 32767, gx: i % 100, az: 1000 });
      w.record(LR.VERT, { t_ms: 5000 + i * 20, h_mm: i, tof_mm: 0xffff, flow_q: 80, baro_pa: 101300, flags: 1 });
      if (i % 5 === 0) w.record(LR.POWER, { t_ms: 5000 + i * 20, vbat_mv: 4100 - i, cell_mv: 4100 - i, used_mah: i / 10, cells: 0x81, current_ca: 350 });
    }
    w.record(LR.EVENT, { t_ms: 17000, level: 0, code: 2, arg: 0 });
    const L = decodeLog(w.data());
    expect(L.bad).toBe(0);
    expect(L.sectors).toBe(w.bytes / SECTOR);
    expect(L.sectors).toBeGreaterThan(5);
    expect(L.att.n).toBe(600);
    expect(L.vert.h[599]).toBeCloseTo(0.599, 9);
    expect(L.info?.name).toBe("ACwing Indoor");
    const s = summarize(L);
    expect(s.minCell).toBeCloseTo(4.1 - 0.595, 6);
    expect(s.maxCurrent).toBeCloseTo(3.5, 9);
    expect(s.durationS).toBeCloseTo(11.98, 6);
  });
});
