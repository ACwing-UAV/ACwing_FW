/**
 * The USB cable as a session with the drone (ADR 0009): telemetry, settings and calibrations, never a flight command.
 * The firmware refuses those anyway (NOT_OVER_USB). They are stopped here too, so that no screen waits for an answer
 * that cannot come, and above all so that no button promises a motor stop that the cable cannot give.
 */
import { encodeCmdFrame } from "../protocol/commands";
import { CalType, OP } from "../protocol/ids";
import type { Transport } from "./transport";

/** what the firmware takes over USB: app_cmd.c usb_allowed(), and log_task.c for the log, the clock and HEARTBEAT */
const USB_OPS: ReadonlySet<number> = new Set([
  OP.HEARTBEAT, OP.PARAM_GET, OP.PARAM_SET, OP.PARAM_SAVE, OP.PARAM_DEFAULTS, OP.PARAM_LIST,
  OP.CAL_START, OP.CAL_CAPTURE, OP.CAL_ABORT, OP.CAL_SAVE, OP.CAL_RESTORE, OP.CAL_SET_REF,
  OP.STREAM_RATES, OP.REQUEST, OP.SET_NAME, OP.SET_TIME, OP.LOG_LIST, OP.LOG_READ, OP.LOG_ERASE,
  OP.FW_INFO, OP.FW_BEGIN, OP.FW_DATA, OP.FW_APPLY, OP.FW_ABORT,
]);

/** may this command go over the link in use? */
export const linkCarries = (kind: Transport["kind"] | null, op: number) => kind !== "usb" || USB_OPS.has(op);

/** the session cannot fly: it goes over the cable */
export const onTheGround = (s: { transport: Transport["kind"] | null }) => s.transport === "usb";

/** pages that make no sense over the cable: the connect page takes their place */
export const needsFlightLink = (page: string, arg?: string) =>
  page === "cockpit" || page === "preflight" || page === "stand" || (page === "calib" && Number(arg) === CalType.MOTORS);

/** where "back" goes from a page of a session */
export const homePage = (s: { link: string; transport: Transport["kind"] | null }) =>
  s.link === "idle" || onTheGround(s) ? "#/connect" : "#/cockpit";

/** The serial port as the session needs it: every command inside a CMD frame. */
export class GroundTransport implements Transport {
  readonly kind = "usb" as const;

  constructor(private port: Transport) {}

  get deviceName() {
    return this.port.deviceName;
  }
  open(...a: Parameters<Transport["open"]>) {
    return this.port.open(...a);
  }
  write(bytes: Uint8Array, timeoutMs?: number) {
    return this.port.write(encodeCmdFrame(bytes), timeoutMs);
  }
  close() {
    return this.port.close();
  }
  rssi() {
    return this.port.rssi();
  }
  mtu() {
    return this.port.mtu();
  }
}
