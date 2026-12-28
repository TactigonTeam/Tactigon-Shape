# test_node

ROS 2 package with two small Tkinter GUIs to publish test messages by hand and watch the answers, without writing any code.

- Package: `test_node` (Python, `ament_python`)
- Dependencies: `rclpy`, `std_msgs`, `braccio_ros_msgs`
- Requires a display (Tkinter) and the `python3-tk` package

| Executable | Purpose |
|---|---|
| `test_node` | Publishes plain strings on the sensor and analyze topics |
| `braccio_tester` | Sends every command supported by the [braccio_ros](../braccio_ros/README.md) node and shows its responses |

## Build and run

Build outside the Python virtual environment (ROS needs the system Python, see the root build notes):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select braccio_ros_msgs test_node
source install/setup.bash

ros2 run test_node test_node
ros2 run test_node braccio_tester
```

## `test_node`: sensor / analyze publisher

A window with two text fields, each with a **Publish** button, and a log of what was sent.

| Topic | Type | Default text |
|---|---|---|
| `/lines/line_1/sensors/sensor_1` | `std_msgs/String` | `new_prediction` |
| `/lines/line_1/analyze` | `std_msgs/String` | `Analyze last batch of data and give me the results` |

Edit the text and press **Publish** to send it. Empty messages are rejected with a warning. Useful to simulate a sensor event or an analyze request for any node listening on these topics.

## `braccio_tester`: Braccio control panel

A window to drive the Arduino Braccio through the `braccio_ros` node. The node must be running and connected to the arm to see real movements.

### Panels

| Panel | Controls | Publishes |
|---|---|---|
| Position | `X`, `Y`, `Z` fields, **Move only** | `BraccioMove` on `/braccio/move`: position only, wrist and gripper unchanged |
| Position | wrist and gripper drop-downs, **Full command** | `BraccioCommand` on `/braccio/command`: position, wrist and gripper together |
| Wrist / Gripper only | **Wrist HORIZONTAL**, **Wrist VERTICAL**, **Gripper OPEN**, **Gripper CLOSE** | `BraccioWrist` on `/braccio/wrist`, `BraccioGripper` on `/braccio/gripper`: only that part changes |
| Home / Motors | **Home**, **On**, **Off** | `BraccioHome`, `BraccioOn`, `BraccioOff` on `/braccio/home`, `/braccio/on`, `/braccio/off` |
| Log | read only | Commands sent (`>>`) and responses received (`<<`) |

Values:

- `X`, `Y`, `Z`: integers in millimetres. Non integer values are rejected with a warning.
- Wrist: `HORIZONTAL` or `VERTICAL`.
- Gripper: `OPEN` or `CLOSE`.
- The drop-downs are used only by **Full command**. The four wrist/gripper buttons send their own state directly.
- Defaults: `X=0`, `Y=100`, `Z=100`, wrist `HORIZONTAL`, gripper `OPEN`.

### Responses

The tester subscribes to `/braccio/status` (`BraccioResponse`) and logs every answer:

```
>> move (0, 100, 100)
<< success=True status=OK move_time=1.23s
```

`status` can be `OK`, `ERROR_1`, `ERROR_2`, `OUT_OF_RANGE`, `TIMEOUT` or `DISCONNECTED`. See the [braccio_ros README](../braccio_ros/README.md) for the meaning of each value.

### Notes

- Topic names are constants at the top of [test_node/braccio_tester.py](test_node/braccio_tester.py). If you change the topics in `braccio_ros.json`, change them there too.
- Partial commands (**Move only**, **Send wrist**, **Send gripper**) rely on the state remembered by the `braccio_ros` node. Before any movement that state is position (0, 100, 100), wrist `HORIZONTAL`, gripper `CLOSE`.
- ROS spinning runs in a background thread and responses are passed to the GUI through a queue, so the window stays responsive.
