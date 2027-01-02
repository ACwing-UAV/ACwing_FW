# ACwing – ROS 2

ROS 2 Lyrical on a Linux PC: the telemetry of the drone as topics, its model, RViz, and programs in Python and C++. Why it is made this way: [ADR 0031](../03%20-%20Docs/decisions/0031-ros2.md), [ADR 0034](../03%20-%20Docs/decisions/0034-program-libraries.md).

**Nothing here can arm the drone**, and programs fly the simulated one only. Tested with made-up data and with the simulator, never with a drone.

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

`pixi run test` builds and runs the tests. Those of `acwing_ros` fly: build the simulator first, `make -j4 sitl` in `00 - FC_FW/Tests/sitl`.

## Programs

Start the [simulator](../00%20-%20FC_FW/Tests/sitl/README.md) with its pilot, `./sitl --pilot 3`, then the bridge:

```bash
pixi run drone tcp:127.0.0.1:5770
```

For the real drone the simulator stays closed, [`acwing-tools phone`](../02%20-%20Tools/01%20-%20Python/README.md#the-real-drone-through-the-app) takes its place and the app passes the orders on; the bridge uses the same port. Over Bluetooth `imu/data` comes at 60 Hz at most, not 240.

Then, in a shell of the workspace, one of the two examples, a square of 1 m:

```bash
ros2 run acwing_ros square.py
```

```bash
ros2 run acwing_ros square
```

The words are those of the [Python library](../02%20-%20Tools/01%20-%20Python/README.md#programs-that-fly-the-drone), with the same errors:

| | Python | C++ |
|---|---|---|
| ROS 2 | `acwing_ros.connect()` | `acwing::run(program, acwing_ros::open())`, [example](src/acwing_ros/examples/square.cpp) |
| without ROS | `acwing.Drone()` | `acwing::run(program)`, [example](src/acwing_cpp/examples/square.cpp), plain CMake in `src/acwing_cpp` |

`connect(node)` and `open(node)` use a node of yours: spin it in another thread, because each order waits for its end.

Without the library, the bridge has:

| | Type | |
|---|---|---|
| `move` | action `acwing_msgs/Move` | m, and **radians** to the left. To cancel it ends the program |
| `land` | action `acwing_msgs/Land` | |
| `hold` | service `std_srvs/Trigger` | ends the program, the drone hovers |
| `cmd_vel` | topic `geometry_msgs/TwistStamped`, frame `base_link` or empty | m/s and rad/s: `linear` x, y, z and `angular.z`. It holds for half a second. The bridge passes on 10 a second at most, and writes a warning when it cannot |

Nav2 sends such a `cmd_vel`, but it also needs the position of the drone, which the bridge does not publish yet. To try it by hand:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.3}}}"
```

They need the permission of the pilot, which `flight_state` shows as `automatic` 9 (`AUTO_GUIDED`).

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
| `port` | USB port, or `tcp:127.0.0.1:5770` for the simulator. If it goes, the bridge waits for it |
| `file`, `speed`, `loop` | capture to replay, 1 = at the pace of the drone, start again at the end |
| `demo` | made-up data |

## Packages

| Folder | |
|---|---|
| `src/acwing_msgs` | messages that have no standard |
| `src/acwing_description` | Mech B1: mass, inertia, motors, sensors. The shape is a sketch |
| `src/acwing_cpp` | C++ library, without ROS |
| `src/acwing_ros` | the way through ROS 2 for the Python and the C++ library |
| `src/acwing_bridge` | `orders` takes the moves, `link` reads, `convert` makes the messages, `axes` and `clock` hold the mathematics, `node` publishes |

The frames are decoded by `acwing_tools` (`02 - Tools/01 - Python`), from the same source as the other PC tools.
