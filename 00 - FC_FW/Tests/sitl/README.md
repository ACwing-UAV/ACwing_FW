# The real firmware on a simulated drone

The flight code of `App/` runs on a PC, Linux or Windows, in closed loop: simulated sensors → estimator → flight core → control → motor values → simulated Mech B1 → sensors. Commands take the way of the app, answers and events come back from there.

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

**On Windows** nothing has to be built: on GitHub, [simulator-windows](https://github.com/ACwing-UAV/ACwing_FW/actions/workflows/simulator-windows.yml), last run on `main`, download `acwing-sim-windows` (it asks for a GitHub account) and start `acwing-sim.exe` from a terminal. The program has no signature, so Windows may ask before the first start.

Then type `arm`, `takeoff 1.5`, `sticks 0 0 0.3 0`, `sticks`, `land`. `guided 1` and then `move 1 0 0 90` fly an order of a program: 1 m ahead while turning left by 90°; `velocity 0.5 0 0 30` is a speed, m/s and degrees per second, until `velocity`. `help` lists the commands, among them the failures: phone, ToF, optical flow, compass, a motor, battery, wind. `--script file` reads them from a file, one per line with its time in front (`6.0 takeoff 1.5`), and `--speed 0` runs as fast as the PC can.

**To try a program** ([ADR 0034](../../../03%20-%20Docs/decisions/0034-program-libraries.md)), let a pilot who works alone arm, take off and allow it within 3 m of the take-off point, again after each landing:

```bash
./sitl --pilot 3
```

Then start a program of the [`acwing` library](../../../02%20-%20Tools/01%20-%20Python/README.md#programs-that-fly-the-drone).

**With ROS 2 or the PC tools:** the port is `tcp:127.0.0.1:5770` (`--port` changes the number), with the telemetry of the USB link. Only programs of the same PC reach it, up to four together: the viewer can look while a program flies (`acwing-tools viewer tcp:127.0.0.1:5770`). In `07_ROS2`:

```bash
pixi run drone tcp:127.0.0.1:5770
```

| File | Content |
|---|---|
| `sitl_world.c` | the drone: rigid body of `../host/plant6.h`, thrust curve, wind, floor, battery |
| `sitl_board.c` | sensors, motor outputs, time, the other tasks |
| `sitl_phone.c` | the phone: heartbeat, sticks, commands as text |
| `sitl_gateway.c` | the orders of a program on the port, as the phone will pass them on |
| `sitl_pilot.c` | the pilot who works alone |
| `sitl_main.c` | real time, commands |
| `sitl_os.c` | clock, keyboard and TCP port, on Linux and on Windows |
| `test_sitl.c` | the flights of the CI |

**What it does not say**

- The numbers of the drone are calculated or assumed: inertia, motor delay, drag, battery. A flight that works here does not prove that the drone flies, and the gains are not to be tuned here.
- No vibration, no ground effect, no aerodynamics of the propellers, no delay of the optical flow sensor, perfect floor.
- Not simulated: GNSS and outdoor flight, radio receiver, flight log, second IMU, Bluetooth bridge, USB. On the real drone a connected USB host blocks the arming; here the port is invisible to the firmware.
