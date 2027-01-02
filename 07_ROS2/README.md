# ACwing – ROS 2

ROS 2 Lyrical on a Linux PC: the telemetry of the drone as topics, its model, RViz. Why it is made this way: [ADR 0031](../03%20-%20Docs/decisions/0031-ros2.md).

**It only reads.** Nothing here can arm or fly the drone. Tested with made-up data, never with a drone.

## Start

Keep the repository in a path **without spaces**: with one, `ros2` and `colcon` do not start.

Install [pixi](https://pixi.sh) once. It brings ROS 2 by itself, in this folder (about 2 GB):

```bash
curl -fsSL https://pixi.sh/install.sh | sh
```

Open a new terminal, then from `07_ROS2`:

```bash
pixi run demo
```

It builds and opens RViz with a made-up drone that turns. With the board on USB:

```bash
pixi run drone /dev/ttyACM0
```

If the port does not open, add your user to the `dialout` group and log in again. With the cable in, the drone does not arm ([ADR 0009](../03%20-%20Docs/decisions/0009-usb-ground-link.md)).

For the ROS 2 commands, open a shell of the workspace:

```bash
pixi shell
```

```bash
source install/setup.bash
```

```bash
ros2 topic list
```

Record everything, or replay a capture of `acwing-tools capture`:

```bash
ros2 bag record -a
```

```bash
ros2 launch acwing_bridge drone.launch.py file:=/path/to/capture.bin
```

`pixi run test` builds and runs the tests.

## Topics

| Topic | Type | Notes |
|---|---|---|
| `imu/data` | `sensor_msgs/Imu` | 240 Hz over USB. Attitude from the filter of the drone, gyro without its bias |
| `imu/mag` | `sensor_msgs/MagneticField` | |
| `flight_state` | `acwing_msgs/FlightState` | armed, mode, automatic flight, failsafes, height, heading |
| `battery` | `sensor_msgs/BatteryState` | the current is negative when the battery gives power, as ROS wants |
| `range/down` | `sensor_msgs/Range` | height from the ToF; no message without a measurement |
| `pressure` | `sensor_msgs/FluidPressure` | |
| `gnss/fix`, `gnss/velocity`, `gnss/altitude_msl` | `NavSatFix`, `TwistStamped`, `Float64` | only with a receiver. The altitude in `gnss/fix` is NaN: ROS wants it above the ellipsoid, the drone has it above the sea |
| `motors` | `acwing_msgs/Motors` | commanded output; rpm and temperature with the telemetry of the ESCs |
| `drone_events` | `acwing_msgs/Event` | a program that starts late still gets the last 20 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | estimator, battery, processor |
| `/tf` | `local_enu` → `base_link` | attitude only, no position |

**Time.** IMU and attitude carry the time of the sample on the drone, moved to the clock of the PC. The other frames have no time of their own: theirs is the arrival.

**North.** East and north are magnetic.

## Parameters of `bridge`

| Name | |
|---|---|
| `port` | USB port. If the cable comes out, the bridge waits for it |
| `file`, `speed`, `loop` | capture to replay, 1 = at the pace of the drone, start again at the end |
| `demo` | made-up data |

## Packages

| Folder | |
|---|---|
| `src/acwing_msgs` | messages that have no standard |
| `src/acwing_description` | Mech B1: mass, inertia, motors, sensors. The shape is a sketch |
| `src/acwing_bridge` | `link` reads, `convert` makes the messages, `axes` and `clock` hold the mathematics, `node` publishes |

The frames are decoded by `acwing_tools` (`02 - Tools/01 - Python`), from the same source as the other PC tools.
