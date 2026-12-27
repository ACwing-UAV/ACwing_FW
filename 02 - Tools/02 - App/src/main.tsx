import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import { Capacitor } from "@capacitor/core";
import { App } from "./App";
import { flightLog } from "./link/flightLog";
import { startAlerts } from "./alerts/alerts";
import { drone } from "./link/drone";
import { releases } from "./fwupdate/releases";
// bundled fonts (no network in the field): Archivo for text, Archivo Narrow for numbers and dense values
import "@fontsource/archivo/400.css";
import "@fontsource/archivo/500.css";
import "@fontsource/archivo/600.css";
import "@fontsource/archivo/700.css";
import "@fontsource/archivo-narrow/500.css";
import "@fontsource/archivo-narrow/600.css";
import "@fontsource/archivo-narrow/700.css";
import "./styles.css";

flightLog.start();
startAlerts();
releases.watch(drone);

// Offline cache for the installed web app (PWA). The native iOS/Android shells bundle the files already.
if (import.meta.env.PROD && !Capacitor.isNativePlatform() && "serviceWorker" in navigator) {
  addEventListener("load", () => navigator.serviceWorker.register("./sw.js").catch(() => undefined));
}

createRoot(document.getElementById("root")!).render(
  <StrictMode>
    <App />
  </StrictMode>,
);
