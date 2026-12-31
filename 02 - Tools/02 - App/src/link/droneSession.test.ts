/** The start of a session on a link that fails meanwhile. */
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Drone } from "./drone";
import { SimTransport } from "../sim/simTransport";
import { Cmd } from "../protocol/commands";
import { CheckId, CheckState, EventCode, EventLevel, FT } from "../protocol/ids";
import { encodeFrame } from "../protocol/frame";
import { encodeEvent } from "../protocol/messages";
import { checkValue } from "../screens/ConnectScreen";

type Inside = { timers: unknown[]; onData(b: Uint8Array): void };

/** mtu() answers when the test says so; the link can be cut by hand */
class SlowMtu extends SimTransport {
  answer: ((mtu: number) => void) | null = null;
  cut: () => void = () => undefined;
  override open(...a: Parameters<SimTransport["open"]>) {
    this.cut = () => (a[1] as (r: string) => void)("cut");
    return super.open(...a);
  }
  override mtu() {
    return new Promise<number>((r) => { this.answer = r; });
  }
}

let d: Drone, link: SlowMtu;
const timers = () => (d as unknown as Inside).timers.length;
beforeEach(() => { vi.useFakeTimers(); d = new Drone(); link = new SlowMtu("indoor"); });
afterEach(async () => { await d.disconnect(); await vi.advanceTimersByTimeAsync(100); vi.useRealTimers(); });

describe("the session starts without waiting for the MTU", () => {
  it("connected at once, the MTU comes later", async () => {
    const p = d.connect(link);
    await vi.advanceTimersByTimeAsync(1000);
    await p;
    expect(d.getSnapshot().link).toBe("connected");
    expect(d.getSnapshot().mtu).toBeNull();
    link.answer!(185);
    await vi.advanceTimersByTimeAsync(10);
    expect(d.getSnapshot().mtu).toBe(185);
  });

  it("disconnected before the answer: idle, no timer left behind", async () => {
    const p = d.connect(link);
    await vi.advanceTimersByTimeAsync(1000);
    await d.disconnect();
    link.answer?.(185);
    await p.catch(() => undefined);
    await vi.advanceTimersByTimeAsync(1000);
    expect(d.getSnapshot().link).toBe("idle");
    expect(d.getSnapshot().mtu).toBeNull();
    expect(timers()).toBe(0);
  });

  it("link cut before the answer: one session after the reconnection, not two", async () => {
    const p = d.connect(link);
    await vi.advanceTimersByTimeAsync(1000);
    const old = link.answer;
    link.cut();
    old?.(185);
    await vi.advanceTimersByTimeAsync(3000);
    await p;
    expect(d.getSnapshot().link).toBe("connected");
    expect(timers()).toBe(2);
  });
});

it("an event repeated inside one received block counts once", async () => {
  void d.connect(link);
  await vi.advanceTimersByTimeAsync(1000);
  const heard = vi.fn();
  d.onEvent(heard);
  const one = encodeFrame(FT.EVENT, encodeEvent({ level: EventLevel.WARN, code: EventCode.RTH_STARTED, arg: 7, text: "x" }));
  (d as unknown as Inside).onData(new Uint8Array([...one, ...one, ...one]));
  expect(heard).toHaveBeenCalledTimes(1);
});

it("the name is cut to 15 bytes, never inside a character", () => {
  const text = (name: string) => new TextDecoder("utf-8", { fatal: true }).decode(Cmd.setName(1, name).subarray(2)).replace(/\0+$/, "");
  expect(text("ABCDEFGHIJKLMNOPQ")).toBe("ABCDEFGHIJKLMNO");
  expect(text("ABCDEFGHIJKLMNè")).toBe("ABCDEFGHIJKLMN");
  expect(text("Casa")).toBe("Casa");
});

it("GNSS without a good fix is not shown as 3D", () => {
  const v = (state: number) => checkValue({ id: CheckId.GNSS, state, value: 5 }, (k) => k, 4);
  expect(v(CheckState.OK)).toBe("3D · 5 sat");
  expect(v(CheckState.WARN)).toBe("5 sat");
});
