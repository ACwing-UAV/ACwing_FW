/** The link in use, in words. */
import type { Transport } from "../link/transport";

export const linkName = (kind: Transport["kind"] | null, t: (k: string) => string) =>
  kind === "sim" ? t("connect.simulator") : kind === "ble" ? "Bluetooth" : kind === "usb" ? "USB" : t("link.notConnected");
