# braccio_ros

ROS 2 node that controls an Arduino Braccio over Bluetooth Low Energy (BLE). It receives commands on ROS 2 topics, converts cartesian coordinates into servo angles and sends them to the arm. The outcome of every command is published on a status topic.

- Package: `braccio_ros` (Python, `ament_python`)
- Messages: `braccio_ros_msgs` (in [../../msgs/braccio_ros_msgs](../../msgs/braccio_ros_msgs))
- Target: ROS 2 Jazzy (Vulcanexus base image)

## Structure

| File | Description |
|---|---|
| `braccio_ros/main.py` | Entry point. Takes the config file path as first argument |
| `braccio_ros/node.py` | `BraccioRosNode`: subscriptions, command handling, status publishing |
| `braccio_ros/client.py` | `BraccioClient`: BLE connection (`bleak`) running in its own asyncio thread, with automatic reconnection |
| `braccio_ros/solver.py` | Inverse kinematics (cartesian mm to base/shoulder/elbow/wrist angles) |
| `braccio_ros/models.py` | Config, enums (`Wrist`, `Gripper`, `CommandStatus`) and BLE command encoding |
| `braccio_ros.json` | Default configuration |
| `Dockerfile`, `entrypoint.sh` | Container build and startup |

## Configuration

The node needs the path of a JSON file ([braccio_ros.json](braccio_ros.json)):

```json
{
    "debug": true,
    "address": "E2:48:72:F0:CC:D6",
    "command_topic": "/braccio/command",
    "move_topic": "/braccio/move",
    "wrist_topic": "/braccio/wrist",
    "gripper_topic": "/braccio/gripper",
    "home_topic": "/braccio/home",
    "on_topic": "/braccio/on",
    "off_topic": "/braccio/off",
    "status_topic": "/braccio/status",
    "command_timeout": 10
}
```

| Key | Default | Description |
|---|---|---|
| `address` | required | BLE address of the Braccio |
| `debug` | `false` | Log every received message |
| `*_topic` | see above | Topic names |
| `command_timeout` | `10` | Seconds to wait for the arm to report the end of a command |

## Topics

### Subscribed

| Topic | Message | Effect |
|---|---|---|
| `/braccio/command` | `BraccioCommand` | Move to `x`, `y`, `z` with the given wrist and gripper state |
| `/braccio/move` | `BraccioMove` | Move to `x`, `y`, `z`. Wrist and gripper unchanged |
| `/braccio/wrist` | `BraccioWrist` | Change the wrist only. Position and gripper unchanged |
| `/braccio/gripper` | `BraccioGripper` | Change the gripper only. Position and wrist unchanged |
| `/braccio/home` | `BraccioHome` | Move to the home position |
| `/braccio/on` | `BraccioOn` | Turn the motors on |
| `/braccio/off` | `BraccioOff` | Turn the motors off |

### Published

| Topic | Message | Description |
|---|---|---|
| `/braccio/status` | `BraccioResponse` | One response for every command received |

## Messages

`BraccioCommand`

```
int16 x
int16 y
int16 z
string wrist_state     # "HORIZONTAL" | "VERTICAL"
string gripper_state   # "OPEN" | "CLOSE"
```

`BraccioMove`: `int16 x`, `int16 y`, `int16 z`.
`BraccioWrist`: `string wrist_state`.
`BraccioGripper`: `string gripper_state`.
`BraccioHome`, `BraccioOn`, `BraccioOff`: empty.

`BraccioResponse`

```
bool success
string status      # name of the status, see below
float32 move_time  # seconds taken by the command
```

Coordinates are in millimetres, with the origin at the base of the arm. `y` must be >= 0 and the point must be within reach of the arm.

### Status values

| `status` | `success` | Meaning |
|---|---|---|
| `OK` | `true` | Command executed |
| `ERROR_1`, `ERROR_2` | `false` | Error reported by the arm, invalid `wrist_state`/`gripper_state`, or internal error |
| `OUT_OF_RANGE` | `false` | Position not reachable (also reported by the arm) |
| `TIMEOUT` | `false` | No answer from the arm within `command_timeout` |
| `DISCONNECTED` | `false` | BLE connection not available |

## Behaviour notes

- Commands are executed one at a time, in the order they are received.
- The node remembers the last position, wrist and gripper. Partial commands (`move`, `wrist`, `gripper`) reuse the rest of the state.
- On the first BLE connection the node moves the arm to the initial state: position (0, 100, 100), wrist `HORIZONTAL`, gripper `CLOSE` (a `BraccioResponse` is published for this move). Later reconnections do not repeat it.
- Partial commands sent before the arm is connected are answered with `DISCONNECTED`.
- Only one BLE client at a time can be connected to the Braccio. Do not run this node together with the Braccio extension of Tactigon Shape.

## Run

### Docker

The build context is the `ros` folder, because the messages package is copied too:

```bash
docker build -f nodes/braccio_ros/Dockerfile -t braccio-ros ./ros
docker run --rm --privileged --net=host -v /var/run/dbus:/var/run/dbus braccio-ros
```

BLE needs access to the host `bluetoothd` through D-Bus, hence the mounted socket. The entrypoint starts the node with `/app/braccio_ros/braccio_ros.json`.

### Local

Requires ROS 2 and `bleak` (`pip install bleak`).

```bash
cd ros
colcon build --packages-select braccio_ros_msgs braccio_ros
source install/setup.bash
ros2 run braccio_ros braccio_ros nodes/braccio_ros/braccio_ros.json
```

## Examples

```bash
# Move and set wrist/gripper
ros2 topic pub --once /braccio/command braccio_ros_msgs/msg/BraccioCommand \
  "{x: 0, y: 100, z: 100, wrist_state: HORIZONTAL, gripper_state: OPEN}"

# Move only
ros2 topic pub --once /braccio/move braccio_ros_msgs/msg/BraccioMove "{x: -100, y: 100, z: -20}"

# Wrist only / gripper only
ros2 topic pub --once /braccio/wrist braccio_ros_msgs/msg/BraccioWrist "{wrist_state: VERTICAL}"
ros2 topic pub --once /braccio/gripper braccio_ros_msgs/msg/BraccioGripper "{gripper_state: CLOSE}"

# Home, motors on/off
ros2 topic pub --once /braccio/home braccio_ros_msgs/msg/BraccioHome "{}"
ros2 topic pub --once /braccio/on braccio_ros_msgs/msg/BraccioOn "{}"
ros2 topic pub --once /braccio/off braccio_ros_msgs/msg/BraccioOff "{}"

# Read the results
ros2 topic echo /braccio/status
```

## BLE protocol

The node uses the Nordic UART service of the Braccio:

- Commands are written to `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`, in chunks of 20 bytes, terminated by `|`.
- Status notifications arrive on `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`.

| Command | String |
|---|---|
| Move | `P,base,shoulder,elbow,wrist,wrist_rotation,gripper|` |
| Home | `H|` |
| On | `1|` |
| Off | `0|` |

`wrist_rotation` is 90 (`HORIZONTAL`) or 0 (`VERTICAL`). `gripper` is 0 (`OPEN`) or 73 (`CLOSE`).
