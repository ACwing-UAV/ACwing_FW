import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { deviceSource, POLL_MS, type PhoneBattery } from "./phoneBattery";

let told: (PhoneBattery | null)[];
beforeEach(() => { vi.useFakeTimers(); told = []; });
afterEach(() => { vi.clearAllTimers(); vi.useRealTimers(); });

it("native battery: read at once and then every 10 s; an error keeps the last value", async () => {
  const getBatteryInfo = vi.fn().mockResolvedValueOnce({ batteryLevel: 0.29, isCharging: false }).mockRejectedValueOnce(new Error("busy"))
    .mockResolvedValue({ batteryLevel: 0.05, isCharging: true });
  deviceSource({ getBatteryInfo })((b) => told.push(b));
  await vi.advanceTimersByTimeAsync(0);
  expect(told).toEqual([{ pct: 29, charging: false }]);
  await vi.advanceTimersByTimeAsync(POLL_MS);
  expect(told).toHaveLength(1);
  await vi.advanceTimersByTimeAsync(POLL_MS);
  expect(told[1]).toEqual({ pct: 5, charging: true });
});

it.each([[{ batteryLevel: -1 }], [{}]])("%j is not a level", async (info) => {
  deviceSource({ getBatteryInfo: async () => info })((b) => told.push(b));
  await vi.advanceTimersByTimeAsync(0);
  expect(told).toEqual([null]);
});
