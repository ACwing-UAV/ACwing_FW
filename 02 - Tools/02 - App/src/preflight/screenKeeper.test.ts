// @vitest-environment happy-dom
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ScreenKeeper, type ScreenBackend } from "./screenKeeper";

let visibility: "visible" | "hidden", refuse: boolean, lose: () => void, k: ScreenKeeper;
const on = vi.fn(async (lost: () => void) => { if (refuse) throw new Error("no"); lose = lost; });
const off = vi.fn(async () => undefined);
const backend: ScreenBackend = { on, off };
const settle = () => vi.advanceTimersByTimeAsync(0);
const page = async (v: typeof visibility) => { visibility = v; document.dispatchEvent(new Event("visibilitychange")); await settle(); };

beforeEach(() => {
  vi.useFakeTimers();
  vi.clearAllMocks();
  visibility = "visible";
  refuse = false;
  vi.spyOn(document, "visibilityState", "get").mockImplementation(() => visibility);
  k = new ScreenKeeper(() => backend);
});
afterEach(() => { k.want(false); vi.restoreAllMocks(); vi.useRealTimers(); });

describe("ScreenKeeper", () => {
  it("is on only after the answer, and lets go when it is no longer wanted", async () => {
    k.want(true);
    expect(k.getSnapshot()).toBe("asking");
    await settle();
    expect(k.getSnapshot()).toBe("on");
    k.want(false);
    expect(k.getSnapshot()).toBe("off");
    expect(off).toHaveBeenCalledTimes(1);
  });

  it("asks again when the page returns", async () => {
    k.want(true);
    await settle();
    await vi.advanceTimersByTimeAsync(5000);
    visibility = "hidden";
    lose();
    expect(k.getSnapshot()).toBe("asking");
    expect(on).toHaveBeenCalledTimes(1);
    await page("visible");
    expect(k.getSnapshot()).toBe("on");
    expect(on).toHaveBeenCalledTimes(2);
  });

  it("refused: says so, and tries again on request", async () => {
    refuse = true;
    k.want(true);
    await settle();
    expect(k.getSnapshot()).toBe("refused");
    refuse = false;
    k.retry();
    await settle();
    expect(k.getSnapshot()).toBe("on");
  });

  it("given and taken back at once with the page visible: refused, no loop", async () => {
    k.want(true);
    await settle();
    lose();
    await settle();
    expect(k.getSnapshot()).toBe("refused");
    expect(on).toHaveBeenCalledTimes(1);
  });

  it("an answer that comes too late is given back", async () => {
    let give = () => {};
    on.mockImplementationOnce(() => new Promise<void>((r) => { give = r; }));
    k.want(true);
    k.want(false);
    off.mockClear();
    give();
    await settle();
    expect(k.getSnapshot()).toBe("off");
    expect(off).toHaveBeenCalledTimes(1);
  });

  it("no way to do it: unsupported", () => {
    k = new ScreenKeeper(() => null);
    k.want(true);
    expect(k.getSnapshot()).toBe("unsupported");
  });
});
