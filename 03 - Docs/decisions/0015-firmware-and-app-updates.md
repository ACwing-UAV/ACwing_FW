# 0015. Firmware and app updates: MCUboot on the FC, the FC as gateway for the flow board, a release manifest on GitHub Pages

- **Status:** Accepted (2026-11-16). The parts on the boards are now in [ADR 0021](0021-h7-bootloader.md) (bootloader), [0022](0022-flow-board-update.md) (flow board), [0023](0023-ble-bridge-update.md) (Bluetooth module), [0024](0024-firmware-transfer.md) (transfer) and [0025](0025-release-keys.md) (keys)
- **Date:** 2026-11-16

## Context

Today the firmware is loaded only with a debugger (ST-LINK / SWD). The flow-bridge firmware is loaded the same way,
on its own board. The app has no idea whether a newer firmware or a newer app exists.

What is asked:

- the firmware of the FC is updated from the app, **over USB and over BLE**;
- at start-up the app checks whether a newer **app** and a newer **firmware** exist, and offers to update both;
- the **FC acts as gateway** for the firmware of the ACwing Flow board (STM32C011 bridge): the app talks only to the FC.

Constraints found in the project:

| Item | Value | Consequence |
|---|---|---|
| flow bridge | STM32C011F4: **16 KB of flash**, 6 KB of RAM | no room for a bootloader of our own |
| C011 system bootloader (ROM, AN2606) | **I2C1 on PB6/PB7**, 7-bit address **0x64** | **the same pins as the Qwiic bus** (the bridge is a target at 0x3B on I2C1 PB6/PB7). The FC can program the bridge through its ROM bootloader over the existing cable, with no new wires; 0x64 is free on the bus |
| app | PWA (service worker) and native iOS/Android (Capacitor) | the PWA can update itself; the native apps update only through the stores |
| BLE | ATT MTU 247 configured (`CFG_BLE_MAX_ATT_MTU`) | about 240 B per write. The rate depends on the phone; to be measured |
| ADR 0009 | USB is a ground link: no flight commands, no arming with a PC | an update is a ground operation: allowed over USB, only while disarmed |

## Decision

### 1. FC: MCUboot, signed images, test-and-confirm

**MCUboot** (open source, bare metal) runs first at reset and starts the application.

- **Replaced by [ADR 0025](0025-release-keys.md)** for the release keys: two instead of one, and how the secret is protected.
- **Signature:** ECDSA P-256, made by `imgtool` in the CI. The private key is a GitHub Actions secret. The public key
  is compiled into MCUboot. A **development key** (in the repository, marked as such) signs local builds for the
  bench; a board with the production MCUboot refuses them.
- **Swap with test and confirm** (`swap-using-move`): the new image is swapped in for one boot. The firmware
  **confirms** it only when it is healthy: IMU running, estimator converged, no reset by the watchdog, disarmed,
  60 s up. A reset before the confirmation (crash, watchdog, power) brings back the old image at the next boot.
  A firmware that cannot fly can never become the confirmed one.
- **Downgrade:** allowed, with an explicit confirmation in the app (useful for testing). There is no security counter
  for now. Revisit it if the drone is sold.
- MCUboot itself is never updated in the field: only with SWD, or with the ROM USB DFU (recovery, §6).

The flash map is in [ADR 0021](0021-h7-bootloader.md) and [ADR 0017](0017-h7-flash-map-and-configuration-journal.md).

### 2. Transfer protocol: protocol v2 over USB and BLE

> **Replaced by [ADR 0024](0024-firmware-transfer.md):** same idea, fewer commands, one image for the whole drone.

The same commands on both links, handled by the AppTask and by a new low-priority **FwTask** that owns the flash
writes. Allowed **only while disarmed and on the ground**; ARM is refused during a transfer.

| Item | Content |
|---|---|
| `FW_INFO` (request → frame) | per target: version, build, maximum size, state (`target` 0 FC, 1 FLOW) |
| `FW_BEGIN` | target, size, SHA-256 of the image → slot 1 erased in the FwTask |
| `FW_DATA` | offset u32 + data (up to 240 B over BLE, 1 KB over USB), sent in a window |
| `FW_STATUS` frame (5 Hz) | phase, next expected offset, progress, error. The app resends from the next offset: no acknowledge per packet, robust to losses and reconnections |
| `FW_END` | SHA-256 and the signature checked **in the application** before anything is marked (the same verification code as MCUboot) |
| `FW_APPLY` | FC: mark slot 1 for test, reboot. FLOW: start the gateway (§3) |
| `FW_ABORT` | stop, slot 1 left invalid |

- Expected time for 165 KB: **USB** a few seconds; **BLE** about 10–40 s, depending on the phone's connection
  interval. To be measured; if it is too slow, request a short connection interval during the transfer.
- During the erase of each internal page CPU1 stalls for about 20 ms. While disarmed this is acceptable: the IMU
  FIFO absorbs it and the attitude estimate keeps running.

### 3. The FC as gateway for the flow board

> **Replaced by [ADR 0022](0022-flow-board-update.md):** the STM32H743 carries the image of the flow board inside its own firmware.

The app sends the flow image to the FC (`target` FLOW) with the same commands. The FC stores it (≤ 16 KB) and checks its signature. Then:

1. the ExtTask stops polling the Qwiic bus;
2. the FC writes a **bootloader-entry command** to the bridge (new CTRL value with a magic byte, so that no stray
   write can trigger it). The bridge jumps to its ROM bootloader;
3. the FC talks AN4221 (the STM32 I²C bootloader protocol) at 0x64:
   - Get ID: it must be the C011;
   - erase;
   - write in 256-byte blocks (the no-stretch commands);
   - read back and compare;
   - Go to 0x08000000;
4. the bridge restarts. The FC reads the new VERSION, and the ExtTask probes again.

Recovery:
- If it fails half way, the bridge flash is empty or partial. The C011 starts its ROM bootloader by itself when its
  flash is empty (empty check, to be confirmed in RM0490), so the FC can retry.
- The flow board can always be reflashed with SWD.

Flow firmware changes:
- the bootloader-entry command;
- a **full version register** (major.minor.patch: today VERSION is 4 + 4 bits);
- the first time, the new firmware is loaded with SWD, because the bridge in the field today cannot enter its
  bootloader on command.

### 4. Releases: manifest and binaries on GitHub Pages

**As built: [ADR 0025](0025-release-keys.md) §4.** The text below is the first plan.

On a tag `vX.Y.Z` a release workflow:

1. builds and signs the FC firmware (one image per `hwRev`), the flow firmware
   and the PWA;
2. attaches the binaries to the **GitHub Release** (permanent history, also for downgrades);
3. publishes on **GitHub Pages**, with the documentation, `releases/manifest.json` and all the release binaries.
   GitHub Pages sends the CORS header, while the Release assets do not, so the PWA could not download them directly.

The documentation workflow and the release workflow share the one Pages deployment. The site build includes the
releases folder, downloaded from the GitHub Releases, so a docs deploy does not remove them.

```json
{
  "schema": 1,
  "app":  { "version": "0.2.0", "minFw": "0.15.0",
            "ios": "https://apps.apple.com/…", "android": "https://play.google.com/…" },
  "fc":   { "N": { "version": "0.16.0", "file": "fc-N-0.16.0.signed.bin", "size": 171520,
                   "sha256": "…", "minApp": "0.2.0", "proto": 2, "notes": "…" },
            "A": { "…": "…" } },
  "flow": { "version": "1.1.0", "file": "flow-1.1.0.signed.bin", "size": 9216, "sha256": "…", "minFc": "0.16.0" }
}
```

`fc` has one entry per `hwRev` (`N` NUCLEO, `A` the ACwing FC rev A): a later FC revision adds its own key.

### 5. Version check and updates in the app

At start-up and on every connection, if online:
- the app downloads the manifest. When offline it skips silently and shows the time of the last check;
- the downloaded firmware is **kept on the device**, so that the update can be done in the field without a network.

It compares:
- its own version (`package.json`);
- the FC firmware (CAPS `fw[]` and `hwRev`);
- the flow firmware (`FW_INFO`, through the FC).

The compatibility fields (`minFw`, `minApp`, `minFc`, the protocol version of CAPS) decide the order:
1. the app first, when the new firmware needs it;
2. then the FC;
3. then the flow board.

**App:**
- **PWA:** the service worker finds the new version, and the app offers "reload to update".
- **iOS / Android:** a notice with the link to the App Store / Play Store (or TestFlight). No code is downloaded
  outside the stores.

**Firmware:**
- an update screen, as for the calibrations;
- the preconditions are shown and checked: disarmed, on the ground, battery ≥ 50 % or USB power, no RC link, motors
  off;
- then the progress, the reboot, and the confirmation that the new firmware is running and confirmed.

The PC tool `acwing-tools fw flash` uses the same protocol over USB, for development and for recovery from a PC.

### 6. Recovery

If the board cannot start at all (MCUboot damaged):
- ROM USB DFU: BOOT0, then STM32CubeProgrammer or
  `dfu-util`;
- or SWD.

This is documented in a guide and not offered by the app.

### 7. Out of scope

- The BLE stack of the radio core in the Bluetooth module: it is updated rarely, and an error leaves the Bluetooth unusable. It stays with
  STM32CubeProgrammer, documented.
- The GPS board firmware (u-blox M10): it is a ROM part with its own tools.

## Consequences

- Every firmware build becomes a signed MCUboot image. The CI builds MCUboot, signs with the development key, and
  checks the image size against the slot.
- A build without MCUboot stays for the development with the debugger. Field updates need MCUboot to be loaded once with SWD.
- The protocol grows by 7 commands and 2 frames: HANDOVER_FW §5 and the app are updated together.
- The flow board needs one more SWD flash, of the version that can enter its bootloader.
- The release key becomes a secret that must not be lost. If it is lost, boards with the production MCUboot can only
  be updated with SWD or ROM DFU.

## Alternatives considered

- **Our own minimal bootloader** (about 12–16 KB, PKA for the signature, copy from staging with power-fail resume).
  Less flash, but every corner case (power loss in the middle of a copy, rollback) would have to be written and
  validated by us. MCUboot already has them and is widely used. Rejected by the owner in favour of MCUboot.
- **ST BLE_Ota** (ST's OTA application): BLE only, ST's own protocol and app, no signature, no USB. Rejected.
- **ROM bootloader only** (USB DFU, reached by a jump from the firmware): no BLE, no signature, no rollback.
  Kept only as recovery.
- **A bootloader of our own on the C011:** there is no room in 16 KB, and the ROM bootloader already listens on the
  right pins.
- **Binaries as GitHub Release assets read by the app:** no CORS, so the PWA cannot download them. Pages is used
  instead.
- **Live update of the web bundle inside the native apps:** fast, but against the spirit of the store rules, and a
  broken bundle would block the app in the field. Rejected by the owner.
