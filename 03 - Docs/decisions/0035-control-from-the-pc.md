# 0035. Control from the PC: the phone passes on the orders

- **Status:** Accepted. Written and tested with simulated drones, never with a phone in the hand or a real drone
- **Date:** 2027-01-02

## Context

Programs in Python, C++ and ROS 2 ([ADR 0034](0034-program-libraries.md)) flew the simulator only. The flight board takes flight commands from one Bluetooth connection, and the pilot's phone holds it: KILL, land and the sticks are there, and have to stay there.

## Decision

**The program runs on the PC, the phone passes its orders on.**

```mermaid
flowchart LR
    A["program<br/>Python, C++, ROS 2"] -- "TCP 5770<br/>this PC only" --> B["acwing-tools phone"]
    B -- "TCP 5771, Wi-Fi<br/>signed" --> C["app, pilot"]
    C -- Bluetooth --> D[drone]
```

1. **The same port as the simulator.** A program does not know which of the two it is flying, and the ROS 2 bridge neither.
2. **The pilot arms, takes off and gives control**, within a radius. In the app it is one more way to fly a program, with the same rules: a stick, "Take control from the PC", leaving the page or covering the app end it, and the drone hovers.
3. **Nothing resumes by itself.** After a silence or a new connection the pilot gives control again.

### What passes

| From the PC | |
|---|---|
| `MOVE`, `VELOCITY`, `LAND`, `HOLD` | while the pilot has given control |
| everything else, or too early | not sent to the drone, refused with `OTHER_LINK`, as the simulator does |

The app gives the orders numbers of its own, and answers a repeated one without flying it twice. A speed goes out once: an old one is worth nothing. To the PC goes the telemetry that the app receives, at the pace of Bluetooth (attitude and IMU 60 Hz at most), and the events; not the settings, nor the flight log.

On the PC one program commands, the first that gives an order. Others can read. When the one that commands goes away, the helper sends `HOLD`.

### When something stops

| | The drone |
|---|---|
| The program ends or is killed | hovers at once |
| PC, Wi-Fi or helper silent for 3 s | the app asks for hover. A speed had already ended after 0.5 s |
| The app or Bluetooth | the failsafe of the flight board, as in every flight |

### The connection

The PC listens, the phone calls: an app in a browser engine cannot listen, and the address is on the screen of the PC.

A QR code carries `ACWING:address:port:code`. The code has 16 random characters (80 bits), new at each start of the helper. Both sides derive their keys from it and from 16 random bytes each. Every message has a counter and a 16-byte HMAC-SHA256: a wrong code, a changed, repeated or missing message closes the connection.

| Against | |
|---|---|
| somebody on the same Wi-Fi who sends orders | refused, without the code |
| somebody who records and sends again | refused: other keys, other counter |
| a web page open on the PC that talks to the ports | refused at the first byte |
| somebody who listens | **not covered**: the telemetry is signed, not encrypted |
| somebody who blocks the Wi-Fi | the drone hovers |
| another program on the same PC | **not covered**: it can give orders as yours can, inside the circle |

## Consequences

- Android and iPhone app only: a page in a browser cannot open a TCP connection. `PcSocketPlugin` does it in Java and Swift, and knows nothing of the format.
- New permissions: camera, for the QR code, and the local network on iOS. Without the camera the address and the code can be written by hand.
- On Android the connection is tied to the network of the PC: a Wi-Fi without internet would otherwise be left for the mobile network.
- Many school networks keep devices apart. The hotspot of the phone is the way around.
- Wi-Fi and Bluetooth share 2.4 GHz in the phone. How much it costs the Bluetooth link is to be measured ([#184](https://github.com/ACwing-UAV/ACwing_FW/issues/184)).
- The firmware does not change, and cannot tell a program on the PC from one made of blocks.

## Alternatives considered

- **PC to drone over Bluetooth.** One connection only: the phone would lose KILL.
- **USB cable between phone and PC.** No Wi-Fi needed, but a cable on the pilot, and iOS does not allow it.
- **A server on the internet.** Delay, accounts, and no flight without a network.
- **WebSocket, without a plugin.** The app is a secure page, and those may open only `wss`, which needs a certificate that no PC in a class has.
- **TLS.** Encrypted as well, but the certificate has the same problem, and a key in the QR code needs TLS-PSK, which the phones do not offer.
- **The firmware accepts a second connection.** A [computer on board](0032-computer-on-board.md) will need its own port; it does not need this one.
