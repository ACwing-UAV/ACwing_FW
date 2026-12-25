# ACwing Pilot

App to fly ACwing drones, read their telemetry, change their settings and
calibrate their sensors. One interface for **PC, Mac, tablets and phones**,
delivered as:

- a **web app / PWA** (Chrome or Edge on Windows, macOS, Linux, Android: they
  support Web Bluetooth), installable from the browser;
- a **native iOS / iPadOS app** and a **native Android app** (Capacitor
  shells around the same code; iOS needs the native app because Safari has no
  Web Bluetooth).

The app talks to the drone **directly over Bluetooth LE**: no server, no
account. The drone ↔ app protocol (v2) and what the firmware has to implement
are in **[HANDOVER_FW.md](HANDOVER_FW.md)**.
What the firmware added since (battery failsafes, flight log, USB log
download) and what the app still has to build for it are in
**[HANDOVER_APP.md](HANDOVER_APP.md)**.
Indoor flight without a radio receiver (screen lock, calls, app switch, kill
path, failsafes) is in **[HANDOVER_INDOOR.md](HANDOVER_INDOOR.md)**. In the app
A1 to A9 are written, except the native `inactive` state of A2. What only a phone can show (screen lock, calls, real
link) is not tested yet: not ready for free indoor flight.

UI languages: English (default), Italiano, Français, Deutsch, Español
(Settings › General).

## Sections

| Route | Section |
|---|---|
| `#/connect` | Connect (Bluetooth, simulator), pre-flight checks, slide to arm |
| `#/preflight` | Indoor drones: phone, screen, failsafe, link test, then slide to arm |
| `#/cockpit` | Flight: HUD, virtual sticks (Mode 1/2), flight modes, arm, auto takeoff (1 m default), auto land, RTH (GPS models), pause, motor kill |
| `#/telemetry` | All telemetry, charts, messages, CSV export of the flight log |
| `#/settings/<general\|controls\|safety\|calibration\|connection\|alerts\|about>` | Settings |
| `#/calib/<1…8>` | Calibration wizards: accelerometer, level trim, gyroscope, compass, optical flow + ToF, battery, motors, ELRS sticks |
| `#/help` | Flight controls reference |
| `#/logs`, `#/logs/view/<key>` | Flight logs: last flight over Bluetooth, all logs over USB, logs on this device, viewer (charts, events), export `.bin` / CSV |

Every screen has a phone layout and a tablet/PC layout. Inputs: touch sticks,
keyboard (W/S, A/D, arrows, T takeoff, L land, H RTH, Space pause), gamepad
(Gamepad API); the ELRS radio always overrides the app. The throttle follows
the source moved last (`ThrottleArbiter` in `src/input/controls.ts`): in ANGLE /
ACRO the touch stick rests at the bottom, the keyboard and a gamepad at the
centre, so merging by magnitude would let the touch stick win. On the keyboard
W/S move a collective that stays where it is left (ANGLE / ACRO), or climb and
descend while held (ALT / POS HOLD).

**Indoor pre-flight** (`src/preflight/`). An indoor drone is armed from `#/preflight`; the cockpit has the same lock.
`checklist.ts` decides what is missing (pure, tested), `usePreflight.ts` feeds it, `PreflightScreen.tsx` and
`ArmGate.tsx` show it. In a browser the page first asks for a confirmation, once for each connection. Outdoor drones
are armed from the connect page as before.

**Firmware 0.20.0 and later, indoors** (`src/link/landsAlone.ts`): after 1 s without the app the drone lands by itself
and goes on landing, whatever `fsAppShort` and `fsAppLong` say. The app reads the version from CAPS. With such a drone
the pre-flight page does not ask for the two parameters, the cockpit says that the landing goes on, and the settings
say that they count outdoors only. With an older or unknown version they are needed as before.

**Screen on** (`src/preflight/screenKeeper.ts`), with every drone, from the pre-flight page or the cockpit until the
disarm: the KeepAwake plugin in the native apps, the Screen Wake Lock API in the browser. Without it (Bluefy, battery
saver) an indoor drone cannot be armed.

**Link quality** (`src/link/linkQuality.ts`, `linkMonitor.ts`, `src/ui/LinkBadge.tsx`), indoor drones: the longest gap
between FLIGHT frames in the last 5 s. Orange above 0.25 s; red, with sound and vibration, above 0.5 s.
`src/preflight/FlightWatch.tsx` gives the alarm, and lands the drone when the phone battery is at 5 %.

**No blind control** (`src/link/rcGate.ts`). RC and HEARTBEAT are sent only while
the page draws, RC also only while the inputs are being read (limit 200 ms for
both). With the page hidden or frozen the app is silent and the drone runs its
failsafe. After a stall up to 1 s control resumes by itself; after a longer one
RC stays neutral, and the cockpit says so, until the sticks are centred. The
gate comes after touch, gamepad and keyboard are merged, so it covers all three.
A stick goes to neutral whenever the grip is lost (`src/input/gripLoss.ts`:
window without focus, page hidden, phone turned; pointer cancelled or captured
elsewhere; stick no longer on screen), and the finger has to press again. The
same events cancel a hold button. In ANGLE / ACRO the neutral throttle is the
centre in the air and the bottom on the ground. The page that asks to turn the
phone keeps the motor stop and Land; while armed it cannot be skipped.

**Control is not given back by itself** (`src/link/controlLease.ts`, indoors only).
After a silence of more than 1 s in flight, a reconnection, or when the drone
reports the app-link failsafe, RC stops and only HEARTBEAT goes out. The cockpit
(`src/ui/ResumePanel.tsx`) shows what the drone reports to be doing, the sticks
have a padlock, and **Resume control** sends `SET_MODE` with the mode the drone
reports. That ends a LAND or a HOLD, whatever started it. Its ACK gives RC back,
neutral until the sticks are centred. Resume needs free sticks (gamepad and
keyboard too) and a drone that hears the app again; Space and the mode buttons do
not work meanwhile. If the drone reports no automatic action while it waits, the
app sends HOLD: the firmware ends the HOLD of its short failsafe by itself when
the link is back, and in ANGLE the last collective would stay. HOLD is never sent
over a LAND, an RTH or a take-off. With the ELRS radio in control there is nothing
to take back. Outdoors RC is back with the link.

**App covered or left** (`src/link/flightGuard.ts`). Indoors, in the
background with the drone in the air: LAND at once and twice more, 40 ms apart,
then neither RC nor HEARTBEAT, so that the failsafe of the drone is the back-up.
Only covered (window without focus): neutral sticks and HOLD, unless the drone
already does something by itself. Armed on the ground: DISARM. Nothing with the
ELRS radio in control, because the firmware executes a LAND or a HOLD of the app
even then, and nothing while a motor stop is under way. **Outdoors**, in the
air, covered or left: neutral sticks and HOLD at once (three times), then, in the
background, silence and the failsafe set in the drone (`fsAppShort`, `fsAppLong`);
moving a stick ends the hover, without a button. Without a position from the
optical flow the hover keeps the height and drifts with the wind. The state comes from `src/link/appLife.ts`: page events,
plus the `pause` / `resume` events of the iOS shell. A call banner or the control
centre may cause no `blur` in the native apps: that needs `@capacitor/app`, which
is not installed.

**One write at a time** (`src/link/writeLane.ts`). Every write to the drone goes
through one lane: KILL, then LAND / DISARM, then the other commands, then the
newest RC or HEARTBEAT (older ones are replaced, never queued). Writes go
without response when the characteristic allows it, because the ACK frame of the
drone is the confirmation. A write that does not return within 200 ms is given
up. The Bluetooth plugin has a queue of its own and gets the same limit, which
iOS and Android obey; in a browser a write that hangs there holds everything
until the link closes. A LAND, a DISARM or a KILL also takes back the orders
that would undo it (a HOLD without an answer yet would stop the landing).

**Motor stop** (`src/link/killSwitch.ts`). KILL is sent every 40 ms until the
drone confirms it (ACK, or DISARMED in the telemetry), for 5 s at most. With the
link down it waits: the app looks for the same drone for 10 s from the press
instead of 5 s from the loss, and KILL is the first write of the new link. After
10 s it is dropped and the app says so. While it is active ARM, TAKEOFF, LAUNCH,
FLIP and MOTOR_TEST are not sent. It does not depend on the page drawing.
On the screen (`src/ui/KillOverlay.tsx`, above every page, message and dialog)
there are two buttons, one beside each stick. On the other pages, and with the
phone upright, they are at the ends of a bar with Land and the way back. Indoors
(`flightArea`, `src/link/killRule.ts`): 0.5 s of hold. Outdoors: 2 s, then a
confirmation in the air if the setting asks for it.

Indoor models (no GPS) are detected from the drone's CAPS frame: every
GPS-only item (RTH, home, distance geofence, GPS failsafe, GPS compass)
disappears and "Return to home" becomes "Land".

## Run

Requirements: **Node.js 24 LTS** (recommended, pinned in `.nvmrc`) or 26 LTS. Minimum 22.12: Vitest 5 and the Capacitor 8 CLI do not run on Node 20, which is also end-of-life.

```bash
cd "02 - Tools/02 - App"
npm install
npm run dev        # http://localhost:5173 – open in Chrome/Edge
npm test           # protocol, simulator, translation and cockpit tests
npm run build      # type-check + production build in dist/
```

No drone at hand: **Connect › Simulator › Outdoor drone (GPS)** or
**Indoor drone (no GPS)**. Tests named `*.dom.test.ts` render the real app on the
simulator with a DOM (`happy-dom`, development only): what the drone receives
when the screen changes under the pilot's hands. The simulator (`src/sim/`) speaks the real byte
protocol, in 20-byte BLE-sized chunks, and is the behavioural reference for the
firmware.

Web Bluetooth needs a secure context: `localhost` or HTTPS. To use a phone on
the same network during development, serve over HTTPS (e.g. `vite --host`
behind a tunnel) or use the native builds.

## Native apps (Capacitor)

```bash
npx cap add ios        # once
npx cap add android    # once
npm run cap:ios        # build, sync, open Xcode
npm run cap:android    # build, sync, open Android Studio
```

- App id `com.acwing.pilot`, name **ACwing Pilot**; icons in `public/icons/`
  (white ACwing mark on #0E1116).
- iOS: add `NSBluetoothAlwaysUsageDescription` to `Info.plist` ("ACwing Pilot
  connects to your drone over Bluetooth.").
- `@capacitor-community/keep-awake` 8.x keeps the screen on (9.x needs Capacitor 9). Run `npm install` before
  `cap sync`: without the plugin the native app falls back to the Wake Lock API of the web view.
- The phone battery is not readable in the iOS web view: the pilot confirms it by hand (`@capacitor/device` would
  read it).
- Android: the `@capacitor-community/bluetooth-le` plugin adds the
  `BLUETOOTH_SCAN`/`BLUETOOTH_CONNECT` permissions; the app scans with
  `neverForLocation`.

## Look and feel

Two themes on the same layout, chosen in Settings › General (night is the default). All colours are tokens in
`src/styles.css` (`:root` for night, `:root[data-theme="day"]` for day); a screen never writes a hex value.

| Token | Role | Night | Day |
|---|---|---|---|
| `--accent` / `--accent-ink` | safety orange: slide to arm, alerts, progress, current step; ink on it | `#ff7a3d` / `#0d0f17` | `#e8580c` / `#12161b` |
| `--warn` | orange as **text** (passes 4.5:1) | `#ff7a3d` | `#b23a09` |
| `--select` / `--select-ink` | what is selected: pressed mode, switch on, primary button | `#eef0f7` / `#0d0f17` | `#12161b` / `#ffffff` |
| `--link` | links and text buttons | `#9db8ff` | `#a33a04` |
| `--crit` | only the motor stop and blocking errors | `#ff5c5c` | `#c42127` |
| `--ok` | checks passed | `#7fe0a8` | `#13703f` |
| `--hud-mark` | aircraft symbol on the horizon | orange | ink |

- Every text/background pair of the tokens is at least 4.5:1 in both themes, graphics at least 3:1 (checked when the
  tokens were set; keep it when changing one).
- Type: Archivo for text and headings, Archivo Narrow (`--display`, `.num`) for numbers and dense values. The fonts
  are bundled (`@fontsource`), so the app looks the same with no network.
- Cockpit: altitude and climb rate on vertical tapes (`ui/tape.tsx`, the scale logic `tapeTicks` is tested), the
  heading scale on top. PC and tablet: a control bar between the sticks (flight mode, slide to arm, motor stop), the
  automatic actions and the battery figures in the right column. Phone landscape: 64 px tapes beside the side buttons.
- Sentence case everywhere, no letter-spaced capitals; flight modes are written Acro, Angle, Alt hold, Pos hold.

## Code map

```
src/
  protocol/   ids.ts (numbers), frame.ts (framing, CRC), messages.ts (frame layouts),
              commands.ts (command layouts), protocol.test.ts
  link/       transport.ts, bleTransport.ts (BLE on web/iOS/Android), serialTransport.ts (USB, Web Serial),
              drone.ts (session store, ACK + retries), flightLog.ts (CSV of the telemetry seen by the app)
  log/        the drone's flight log: format.ts (decoder, encoder, CSV as the Python tools),
              client.ts (LOG_LIST/READ/ERASE), ports.ts (BLE, USB), store.ts (IndexedDB),
              session.ts (Flight logs screen state), share.ts (export); testdata/ (firmware test vector)
  sim/        simDrone.ts (reference drone, flight log included), simTransport.ts (BLE), simUsbTransport.ts (USB)
  preflight/  indoor pre-flight page, arm lock, screen on, phone battery, watch in flight
  screens/    Connect, Cockpit, Telemetry, Help, Logs, settings/*
  calib/      Wizard.tsx (shared shell), wizards.tsx (8 calibrations)
  alerts/     events → toast, voice (speechSynthesis, app language), vibration; callouts
  input/      sticks/keyboard/gamepad mapping, haptics
  i18n/       en (source), it, fr, de, es
  settings/   app-side preferences (this device only)
  ui/         hooks, kit (controls, toasts), icons, formatting, flight widgets, timeChart
```

Drone-side settings (parameters, calibrations) live on the drone; app-side
preferences (language, units, theme, stick feel, voice) live on the device.

## Status

- App, protocol v2, simulator: complete.
- Firmware side: protocol v2 implemented (firmware 0.4.0+); firmware 0.5.0
  adds battery failsafes, the flight log and USB log download
  ([HANDOVER_APP.md](HANDOVER_APP.md) lists the app work for them).
- Flight logs (firmware 0.5.0): the last flight over Bluetooth on every
  platform; every log and erase over USB in Chrome/Edge (PC, Mac, Android
  Chrome) through Web Serial. Not on iPhone/iPad (no USB serial) nor inside
  the native Android app yet (needs a USB-serial Capacitor plugin).
- Not yet: USB and Wi‑Fi as flight links, firmware update from the app.

In development builds (`npm run dev`) the simulated drone is reachable from the
browser console as `acwingSim`, e.g. `acwingSim.usedMah = 440` to drain its
battery, `acwingSim.battMonitorLost = true` to stop its battery monitor.
