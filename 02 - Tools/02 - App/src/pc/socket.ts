/** A TCP connection to a PC. Only the installed app has one: a web page cannot open it. */
import { Capacitor, registerPlugin, type PluginListenerHandle } from "@capacitor/core";

export interface PcSocket {
  write(bytes: Uint8Array): void;
  close(): void;
}
export interface SocketEvents { data: (bytes: Uint8Array) => void; closed: () => void }
/** rejects when nobody answers there */
export type OpenSocket = (host: string, port: number, on: SocketEvents) => Promise<PcSocket>;

/** PcSocketPlugin.java and PcSocketPlugin.swift. One connection at a time; `id` tells the events of an old one apart. */
interface Plugin {
  open(o: { host: string; port: number; id: number }): Promise<void>;
  write(o: { data: string }): Promise<void>;
  close(): Promise<void>;
  addListener(event: "data", fn: (e: { id: number; data: string }) => void): Promise<PluginListenerHandle>;
  addListener(event: "closed", fn: (e: { id: number }) => void): Promise<PluginListenerHandle>;
}

const text = (b: Uint8Array) => btoa(String.fromCharCode(...b));
const bytes = (s: string) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));

export const canOpenSocket = () => Capacitor.isNativePlatform();

let plugin: Plugin | null = null, last = 0;
export const openSocket: OpenSocket = async (host, port, on) => {
  plugin ??= registerPlugin<Plugin>("PcSocket");
  const p = plugin, id = ++last;
  const listening = await Promise.all([
    p.addListener("data", (e) => { if (e.id === id) on.data(bytes(e.data)); }),
    p.addListener("closed", (e) => { if (e.id === id) { leave(); on.closed(); } }),
  ]);
  const leave = () => listening.forEach((l) => void l.remove());
  try {
    await p.open({ host, port, id });
  } catch (e) {
    leave();
    throw e;
  }
  return {
    write: (b) => void p.write({ data: text(b) }).catch(() => undefined),        // broken: "closed" says it
    close: () => { leave(); void p.close().catch(() => undefined); },
  };
};
