import { useEffect } from "react";
import { useDrone, useRoute, useSettings } from "./ui/hooks";
import { Toasts } from "./ui/kit";
import { FlightWatch } from "./preflight/FlightWatch";
import { PreflightScreen } from "./preflight/PreflightScreen";
import { ConnectScreen } from "./screens/ConnectScreen";
import { CockpitScreen } from "./screens/CockpitScreen";
import { TelemetryScreen } from "./screens/TelemetryScreen";
import { SettingsScreen } from "./screens/settings/SettingsScreen";
import { HelpScreen } from "./screens/HelpScreen";
import { MapKeeper } from "./map/CockpitMapLayer";
import { MapScreen } from "./screens/MapScreen";
import { FirmwareScreen } from "./screens/FirmwareScreen";
import { PcScreen } from "./pc/PcScreen";
import { ProgramScreen } from "./programs/ProgramScreen";
import { StandScreen } from "./stand/StandScreen";
import { LogsScreen } from "./screens/LogsScreen";
import { CalibRoute } from "./calib/wizards";
import { KillOverlay } from "./ui/KillOverlay";
import { GroundLinkNotice } from "./ui/GroundLinkNotice";
import { LinkWatcher } from "./link/LinkWatcher";
import { appLife } from "./link/appLife";
import { guardFlight } from "./link/flightGuard";
import { withGripLoss } from "./input/gripLoss";
import { attachBackButton } from "./input/backButton";
import { drone } from "./link/drone";
import { needsFlightLink, onTheGround } from "./link/groundLink";

/** Tells the link that the page draws. With the page hidden or frozen, or the app gone after an error, it stops, and
 *  with it RC and HEARTBEAT (rcGate.ts). */
function useDrawPulse() {
  useEffect(() => {
    let raf = 0;
    const frame = () => {
      drone.gate?.drawn();
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(raf);
  }, []);
}

export function App() {
  useDrawPulse();
  useEffect(() => guardFlight(drone, withGripLoss(appLife())), []);
  useEffect(() => attachBackButton(), []);
  const [page, arg, arg2] = useRoute();
  const ground = onTheGround(useDrone());
  const st = useSettings();
  useEffect(() => {
    document.documentElement.dataset.theme = st.theme;
    document.documentElement.lang = st.lang;
    document.querySelector('meta[name="theme-color"]')?.setAttribute("content", st.theme === "day" ? "#F4F6F8" : "#0E1116");
  }, [st.theme, st.lang]);

  let screen;
  switch (ground && needsFlightLink(page, arg) ? "connect" : page) {
    case "cockpit": screen = <CockpitScreen />; break;
    case "preflight": screen = <PreflightScreen next={arg === "programs" ? "programs/fly" : arg === "pc" ? "programs/pc" : "cockpit"} />; break;
    case "telemetry": screen = <TelemetryScreen />; break;
    case "settings": screen = <SettingsScreen section={arg} />; break;
    case "calib": screen = <CalibRoute key={arg} type={Number(arg)} />; break;
    case "help": screen = <HelpScreen />; break;
    case "logs": screen = <LogsScreen sub={arg} arg={arg2} />; break;
    case "map": screen = <MapScreen />; break;
    case "programs": screen = arg === "pc" ? <PcScreen /> : <ProgramScreen view={arg} />; break;
    case "stand": screen = <StandScreen />; break;
    case "firmware": screen = <FirmwareScreen />; break;
    default: screen = <ConnectScreen />;
  }
  return (
    <>
      {screen}
      <LinkWatcher />
      <MapKeeper />
      <FlightWatch />
      <Toasts />
      {ground ? <GroundLinkNotice /> : <KillOverlay />}
    </>
  );
}
