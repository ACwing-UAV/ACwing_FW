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
A1 to A9 are written. What only a phone can show (screen lock, calls, real link) is not tested yet: not ready for free
indoor flight.

UI languages: English (default), Italiano, Français, Deutsch, Español
(Settings › General).

## Sections

| Route | Section |
|---|---|
| `#/connect` | Connect (Bluetooth, USB cable for the setup, simulator), pre-flight checks, slide to arm |
| `#/preflight` | Indoor drones: phone, screen, failsafe, link test, then slide to arm |
| `#/cockpit` | Flight: HUD, virtual sticks (Mode 1/2), flight modes, arm, auto takeoff (1 m default), auto land, pause, motor kill |
| `#/telemetry` | All telemetry, charts, messages, CSV export of the flight log |
| `#/settings/<general\|controls\|safety\|calibration\|connection\|alerts\|about>` | Settings |
| `#/calib/<1…8>` | Calibration wizards: accelerometer, level trim, gyroscope, compass, optical flow + ToF, battery, motors, ELRS sticks |
| `#/stand` | Tuning stand (firmware 0.57, Bluetooth): how to mount the drone, checks, start, "Stop the test" between the two KILL, results of roll and pitch and how well they agree. Leaving the page or the app stops the motors. Opened from Settings, Calibration |
| `#/programs`, `#/programs/try`, `#/programs/fly` | Programs made of blocks (Blockly, [ADR 0033](../../03%20-%20Docs/decisions/0033-guided-mode.md)), also shown as Python, kept on this device. "Try" flies a simulated drone of its own, without touching the one connected. "Fly" (firmware 0.59, Bluetooth) has three steps taken by the pilot: arm, take off, allow the program within a radius. Between the two KILL: "Stop the program" and "Land". A stick, leaving the page or covering the app also ends the program: the drone hovers |
| `#/programs/pc` | Control from the PC ([ADR 0035](../../03%20-%20Docs/decisions/0035-control-from-the-pc.md), Android and iPhone app): scan the code of `acwing-tools phone`, then the same three steps; a program in Python, C++ or ROS 2 on the PC gives the orders. "Take control from the PC" and "Land" between the two KILL. PC silent for 3 s: hover |
| `#/help` | Flight controls reference |
| `#/logs`, `#/logs/view/<key>` | Flight logs: last flight over Bluetooth, all logs over USB, logs on this device, viewer (charts, events), export `.bin` / CSV |
| `#/map` | Map, on the ground: last known position of the drone, "Find the drone" (siren of the motors, firmware 0.56), areas saved for flights without a network |
| `#/firmware` | Firmware update over Bluetooth or USB: take a published version or choose a signed file, send it, follow the restart and the confirmation |

Every screen has a phone layout and a tablet/PC layout. Inputs: touch sticks,
keyboard (W/S, A/D, arrows, T takeoff, L land, Space pause), gamepad
(Gamepad API); the ELRS radio always overrides the app. The throttle follows
the source moved last (`ThrottleArbiter` in `src/input/controls.ts`): in ANGLE /
ACRO the touch stick rests at the bottom, the keyboard and a gamepad at the
centre, so merging by magnitude would let the touch stick win. On the keyboard
W/S move a collective that stays where it is left (ANGLE / ACRO), or climb and
descend while held (ALT / POS HOLD).
If the gamepad that drives the throttle goes away (battery, Bluetooth, cable),
the throttle of every source goes to rest and the app orders HOLD: the drone
hovers until a touch stick moves.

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
Only covered (window without focus): neutral sticks and HOLD three times, unless the drone
already does something by itself. Armed on the ground: DISARM. Nothing with the
ELRS radio in control, because the firmware executes a LAND or a HOLD of the app
even then, and nothing while a motor stop is under way. **Outdoors**, in the
air, covered or left: neutral sticks and HOLD at once (three times), then, in the
background, silence and the failsafe set in the drone (`fsAppShort`, `fsAppLong`);
moving a stick ends the hover, without a button. Without a position from the
optical flow or, outdoors, a good GPS position (firmware 0.48) the hover keeps the height and drifts with the wind.
**The hover is temporary**, indoors and outdoors: still covered after `fsHoverTime`, the app orders LAND; in the background
the drone ends the hover by itself, after the same time of silence (firmware 0.22.0).

**In the native apps** the system itself says when the app loses the screen or the
touches (`src/link/appLife.ts`, plugin `@capacitor/app`): home gesture, app
switcher, lock button, control centre, notification shade. Then HOLD, indoors and
outdoors, as in the browser. With the notifications open the drone hovers for
`fsHoverTime` (5 s, Settings › Safety), then the app orders LAND. The background follows only when the app is really left:
indoors LAND, then silence.
The two systems use different names for these moments: the table is in the file.

**Time of the app** (`src/link/appClock.ts`). RC and HEARTBEAT carry the time of the app, so that the drone finds the
frames that waited in the phone or in the radio (`HANDOVER_FW.md` §6). The clock never goes back, and it counts the time
that the phone slept.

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
GPS-only item (home, GPS failsafe, GPS compass)
disappears. "Return to home" and the largest distance need
firmware 0.49 and the GPS board (`src/link/goesHome.ts`).

**Map** (`src/map/`, [ADR 0028](../../03%20-%20Docs/decisions/0028-app-map.md)). With a GPS drone, a button of the cockpit puts the map in the
place of the horizon: drone, track, home and the circle of `gfMaxDist`. It is built **on the ground**, as soon as the drone has a
position: loading it in flight could stop the page for longer than 200 ms, and then no RC goes out. Without a network the ground is
missing, not the rest: save the area before you leave, from `#/map`. Only `mapView.ts` may import `maplibre-gl` (a test checks it).
Settings › General › "Map in the cockpit" switches it off, together with its requests to the map server.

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

The projects in `ios/` and `android/` are versioned. `npx cap sync` copies the web build into them.

```bash
npm ci                 # first: the native projects read the plugins from node_modules
npm run cap:ios        # build, sync, open Xcode (Mac)
npm run cap:android    # build, sync, open Android Studio
```

Every change of the app, but not of its documents, is built on GitHub (`.github/workflows/app-native.yml`): an Android
APK that can be installed. An iOS build for the simulator (`app-ios.yml`) only proves that the project compiles: it runs
when `ios/`, the packages or the Capacitor configuration change. GitHub has few Macs: the job is cancelled when none is
free in 15 minutes ("not acquired by Runner"). That is no error of the app: **Re-run failed jobs**.

### Android: install the APK

1. On GitHub, signed in: **Actions › app-native ›** the newest green run of `main` **› Artifacts ›
   acwing-pilot-debug-apk**. It is kept for 30 days.
2. Unzip it and copy `acwing-pilot-debug.apk` to the phone (USB, cloud, or download it with the phone).
3. Open it on the phone. Android asks once to allow the app that opens it (Files, Chrome) to install unknown apps.
4. Start **ACwing Pilot**, press **Connect** and allow **Nearby devices**. On Android 11 and earlier the permission is
   called **Location** and the location of the phone must be on: those versions need it to find Bluetooth devices.

To update: every build on GitHub is signed with a new test key, so Android refuses to install one over the other.
Uninstall the old app first. The settings of the app and the logs saved on the phone are lost; those of the drone are
not. A fixed key would solve it: it has to be a secret of the owner, not a file in this repository.

### iPhone: with a Mac and a free Apple ID

No payment. The app works for **7 days**, then it has to be installed again
([limits of a free account](https://developer.apple.com/support/compare-memberships/): 7 days, 3 devices, 3 apps on
each device).

**What you need**

| | Version |
|---|---|
| Xcode, from the Mac App Store | 26 or later. It must know the iOS of your iPhone: an iPhone with iOS 27 wants Xcode 27 |
| macOS | 15.6 for Xcode 26.0 to 26.3; 26.2 for Xcode 26.4 to 26.6; 26.6 for Xcode 27 ([table](https://developer.apple.com/support/xcode/)) |
| iPhone | iOS 15 or later with Xcode 26, iOS 17 or later with Xcode 27 |
| Node.js, from [nodejs.org](https://nodejs.org) | 24 (LTS), the version in `.nvmrc` |
| | an Apple ID, a USB cable, about 40 GB free on the Mac |

**Once: prepare the Mac**

1. Open Xcode once. Accept the licence, and let it install the **iOS** platform when it asks.
2. **Xcode › Settings › Accounts › +  › Apple ID**: sign in. A team with your name and "(Personal Team)" appears.
3. In the same window select the team, **Manage Certificates… › + › Apple Development**.
4. Open the **Terminal** app and type these lines, one at a time:

   ```bash
   cd ~/Documents
   git clone https://github.com/ACwing-UAV/ACwing_FW.git
   cd "ACwing_FW/02 - Tools/02 - App"
   npm ci
   ```

5. Tell the project who signs. This finds the code of your team in the certificate of step 3 and writes it, with an app
   id of your own, in `ios/local.xcconfig`. Git ignores that file, so there is nothing to commit:

   ```bash
   TEAM=$(security find-certificate -c "Apple Development" -p | openssl x509 -noout -subject | grep -oE 'OU ?= ?[A-Z0-9]{10}' | tail -c 11)
   echo "DEVELOPMENT_TEAM = $TEAM" > ios/local.xcconfig
   echo "PRODUCT_BUNDLE_IDENTIFIER = com.acwing.pilot.$TEAM" >> ios/local.xcconfig
   cat ios/local.xcconfig
   ```

   The first line must show ten letters and digits after `=`. An app id belongs to one team only: with your own one,
   Apple does not refuse it, and `com.acwing.pilot` stays free for a future paid account.

**Install**

6. In the Terminal, in the same folder: `npm run cap:ios`. Xcode opens the project.
7. Connect the iPhone with the cable, unlock it and tap **Trust** on it.
8. In the bar at the top of Xcode: scheme **App**, and next to it your **iPhone** (not a simulator).
9. The first time, the iPhone needs Developer Mode: on the iPhone **Settings › Privacy & Security › Developer Mode**,
   switch it on, restart, confirm. The entry appears only after the iPhone has been connected to Xcode.
10. Press **▶** in Xcode. The first build takes some minutes. If the Mac asks for the password for the "Apple
    Development" key: it is the password of the Mac, then **Always Allow**.
11. If the iPhone says **Untrusted Developer**: on the iPhone, with internet, **Settings › General › VPN & Device
    Management ›** your Apple ID **› Trust**. Press ▶ again.
12. Start ACwing Pilot from the home screen, without the cable, and allow **Bluetooth**.

**After 7 days**, or for a new version: the app no longer opens. In the Terminal go to the folder, `git pull`,
`npm ci`, then steps 6, 7 and 10. Do not delete the app first: its settings and logs stay. Install it again the day
before you fly, not at the field.

**If something goes wrong**

- *No team, or `DEVELOPMENT_TEAM =` is empty*: repeat steps 3 and 5. To choose the team by hand: in Xcode click
  **App** (blue icon) **› target App › Signing & Capabilities › Team**. Xcode then writes it in the project file. Read
  it with `git diff ios`, put it in `ios/local.xcconfig`, and undo with `git checkout -- ios`.
- *"Failed to register bundle identifier"*: add some letters to `PRODUCT_BUNDLE_IDENTIFIER` in `ios/local.xcconfig`.
- *Xcode offers "Update to recommended settings"*: do not accept, it changes the project file.
- *"No such module 'Capacitor'"*: wait for the packages (**File › Packages › Resolve Package Versions**); `npm ci` must
  have run.

### iPhone: TestFlight

With the [Apple Developer Program](https://developer.apple.com/support/enrollment/) (99 USD a year) the app is
installed from Apple's TestFlight app, without a cable; a build works for
[90 days](https://developer.apple.com/help/app-store-connect/test-a-beta-version/testflight-overview). From the Mac:
**Product › Archive › Distribute App**. From GitHub without a Mac the owner has to give, as repository secrets, never
as files: an App Store Connect API key (key, key id, issuer id), a distribution certificate with its password, and a
provisioning profile for `com.acwing.pilot`; and to create the app once in App Store Connect. That job is not written.

### What the shells do

- **Life of the app** (`src/link/appLife.ts`, plugin `@capacitor/app`): see "App covered or left" above.
- **Screen on:** `@capacitor-community/keep-awake` 8.x (9.x needs Capacitor 9).
- **Phone battery:** `@capacitor/device`, read every 10 s. No confirmation by hand, unlike Safari.
- **Landscape only**, both ways round: the phone cannot turn the cockpit upright in flight. Android tablets may ignore
  it; the page then asks to turn, as in the browser.
- **Android** (`MainActivity.java`, `FlightScreen.java`): full screen without system bars; swipes from the left and
  right edge go to the sticks, not to "back"; the back button does nothing in flight (`src/input/backButton.ts`). The
  home gesture at the bottom cannot be taken: in full screen the first swipe shows the bars, the second one leaves.
- **iOS** (`FlightViewController.swift`): an edge swipe goes to the page first, the system needs a second one.
- **Permissions.** iOS: Bluetooth, camera and local network (the last two for the control from the PC). Android 12 and later: `BLUETOOTH_SCAN` (`neverForLocation`) and
  `BLUETOOTH_CONNECT`, no location. Android 7 to 11: location, only for the scan.
- **No Bluetooth in the background** (iOS `bluetooth-central`, Android foreground service), on purpose. A link that
  nobody watches is not control: it could only delay the failsafe of the drone, which starts with the silence. The last
  orders do not need it: they go out before the background.
- Nothing that signs is versioned: `.gitignore` lists keys, certificates and profiles.

## Look and feel

Two themes on the same layout, chosen in Settings › General (night is the default). All colours are tokens in
`src/styles.css` (`:root` for night, `:root[data-theme="day"]` for day); a screen never writes a hex value. The ground map is
drawn by WebGL, which does not read them: its colours are in `src/map/mapStyle.ts`.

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
              groundLink.ts (the session over the cable: what it carries, which pages it has), connectUsb.ts,
              drone.ts (session store, ACK + retries), flightLog.ts (CSV of the telemetry seen by the app)
  log/        the drone's flight log: format.ts (decoder, encoder, CSV as the Python tools),
              client.ts (LOG_LIST/READ/ERASE), ports.ts (BLE, USB), store.ts (IndexedDB),
              session.ts (Flight logs screen state), share.ts (export); testdata/ (firmware test vector)
  map/        geo.ts (geometry), track.ts (track, home, last position), provider.ts (OpenFreeMap), tiles.ts and tileStore.ts
              (saved areas), mapStyle.ts, mapView.ts (the only file that loads MapLibre), cockpitMap.ts, CockpitMapLayer.tsx
  fwupdate/   image.ts (the signed file), client.ts (sends it, port of `acwing-tools fw flash`), links.ts (BLE, USB),
              releases.ts (published versions, copy kept on the device),
              session.ts (transfer, restart, confirmation; goes on without the screen)
  sim/        simDrone.ts (reference drone, flight log included), simGuided.ts (guided mode), simFirmware.ts (its firmware update), simTransport.ts (BLE), simUsbTransport.ts (USB)
  programs/   program.ts (walks the blocks as saved, and checks them before the flight), motion.ts, python.ts, examples.ts,
              store.ts (this device), runner.ts (one order at a time to the drone), track.ts (drawn from the speed reported),
              tryout.ts (the same on a simulated drone), blocks.ts (the only file that loads Blockly), the page and its panes
  pc/         channel.ts (the signed messages), socket.ts (native TCP plugin), pcLink.ts (connection), pcFlight.ts (what the PC may
              ask, and the log), Scanner.tsx (QR code), the page
  preflight/  indoor pre-flight page, arm lock, screen on, phone battery, watch in flight
  screens/    Connect, Cockpit, Telemetry, Map, Help, Logs, Firmware, settings/*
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
- Firmware update (firmware 0.46.0, flight board with the STM32H743): over Bluetooth
  on every platform, over USB in Chrome/Edge. The published versions come from
  the documentation site, read at the start and at a connection, at most once an hour; the file taken stays on the device,
  for the field without a network. Nothing is sent, but GitHub sees the address of the device. A new version is told on
  Connect and in Settings, never in flight. No release exists yet: tried with the simulator and invented ones.
- Not yet: USB and Wi‑Fi as flight links.

In development builds (`npm run dev`) the simulated drone is reachable from the
browser console as `acwingSim`, e.g. `acwingSim.usedMah = 440` to drain its
battery, `acwingSim.battMonitorLost = true` to stop its battery monitor.
