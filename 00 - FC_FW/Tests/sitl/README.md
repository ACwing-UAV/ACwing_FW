# The real firmware on a simulated drone

The flight code of `App/` runs on a Linux PC in closed loop: simulated sensors → estimator → flight core → control → motor values → simulated Mech B1 → sensors. Commands take the way of the app, answers and events come back from there.

```bash
make -j
```

builds and runs the flights of `test_sitl.c`, a few seconds. To fly by hand:

```bash
make -j sitl
```

```bash
./sitl
```

Then type `arm`, `takeoff 1.5`, `sticks 0 0 0.3 0`, `sticks`, `land`. `guided 1` and then `move 1 0 0 90` fly an order of a program: 1 m ahead while turning left by 90°. `help` lists the commands, among them the failures: phone, ToF, optical flow, compass, a motor, battery, wind. `--script file` reads them from a file, one per line with its time in front (`6.0 takeoff 1.5`), and `--speed 0` runs as fast as the PC can.

**With ROS 2 or the PC tools:** `/tmp/acwing-sim` is a virtual serial port with the telemetry of the USB link. In `07_ROS2`:

```bash
pixi run drone /tmp/acwing-sim
```

| File | Content |
|---|---|
| `sitl_world.c` | the drone: rigid body of `../host/plant6.h`, thrust curve, wind, floor, battery |
| `sitl_board.c` | sensors, motor outputs, time, the other tasks |
| `sitl_phone.c` | the phone: heartbeat, sticks, commands as text |
| `sitl_main.c` | real time, keyboard, virtual port |
| `test_sitl.c` | the flights of the CI |

**What it does not say**

- The numbers of the drone are calculated or assumed: inertia, motor delay, drag, battery. A flight that works here does not prove that the drone flies, and the gains are not to be tuned here.
- No vibration, no ground effect, no aerodynamics of the propellers, no delay of the optical flow sensor, perfect floor.
- Not simulated: GNSS and outdoor flight, radio receiver, flight log, second IMU, Bluetooth bridge, USB. On the real drone a connected USB host blocks the arming; here the port is invisible to the firmware.
