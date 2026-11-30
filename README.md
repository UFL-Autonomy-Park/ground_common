# ground_common

The ROS 2 stack the UF Autonomy Park's ground robots run with: the Unitree
Go1 and B1 and the Clearpath Husky and Jackal. It starts the sensors and
localization, gives the robot's position in the park's frame, turns
park-frame velocity commands into the robot's own, and stops every robot
when the lab PC's dead man's switch stops. Your experiment's code runs next
to it.

ROS 2 Humble, Ubuntu 22.04. On a robot's Jetson it runs as a part of
[ground_docker](https://github.com/UFL-Autonomy-Park/ground_docker).

## Packages

| Package | What it does |
|---|---|
| `ground_bringup` | Launch files, and every parameter file (`param/`) |
| `ground_cmd_interface` | The robot's position, heading and velocity in the park frame (`autonomy_park/pose`, `twist`, TF) |
| `holonomic_interpreter` | Park-frame velocity commands to forward speed and yaw rate (`cmd_vel`) |
| `ground_sign_of_life` | The dead man's switch (`/sign_of_life`) |
| `ground_teleop` | DualSense velocity commands in the park frame, with a deadman button |
| `unitree_interfaces` | Unitree drivers (`unitree_velocity_interface`, `unitree_legged_real`, `unitree_msgs`) |
| `emlid_interface` | Emlid GNSS receiver |

## The park frame

The same frame as [aero_common](https://github.com/UFL-Autonomy-Park/aero_common)'s:
origin 29.628147 N, 82.360333 W, the center of the park; x along the park's
long side, 33.83072 deg clockwise (seen from above) from true east; y along
its short side; z up, 0 for ground robots. Yaw 0 points along +x and
increases counterclockwise. `ground_bringup/param/park_frame.yaml` is the
only copy: navsat_transform's datum comes from it, so `odometry/global`
(frame `<namespace>/map`) is true east, north from the park origin, and
`ground_cmd_interface` rotates that into `autonomy_park`.

## Topics

Under the robot's namespace, except `/sign_of_life`.

| Topic | Type | From | Contents |
|---|---|---|---|
| `autonomy_park/pose` | `geometry_msgs/PoseStamped` | `ground_cmd_interface` | Position and yaw, park frame, z 0; `odometry/global`'s stamp |
| `autonomy_park/twist` | `geometry_msgs/TwistStamped` | `ground_cmd_interface` | Velocity, park frame; yaw rate |
| TF `autonomy_park` → `<namespace>/map` | | `ground_cmd_interface` | Static: the park rotation |
| `autonomy_park/setpoint_velocity/cmd_vel` | `geometry_msgs/TwistStamped` | Your program | Velocity command, park frame (x, y) |
| `cmd_vel` | `geometry_msgs/Twist` | `holonomic_interpreter` | Forward speed and yaw rate; zeros 1.0 s after the last command |
| `/sign_of_life` | `std_msgs/Empty` | `sign_of_life`, on the lab PC | 5 Hz, best effort |

## The dead man's switch

A robot moves only while `/sign_of_life` keeps arriving: within 0.6 s
(`sign_of_life_timeout_s`, three missed messages), judged by arrival time,
so clock sync does not matter. Without it the driver sends only zeros, and
needs a new command after it comes back. **On the lab PC**, while robots may
move:

```bash
ros2 run ground_sign_of_life sign_of_life
```

Ctrl-C stops every robot.

## Teleop

Tested only on the Unitree Go1. **On the lab PC**, with the dead man's
switch running (above) and the white DualSense plugged in (aero_common's):

```bash
ros2 launch ground_bringup teleop.launch.py robot:=go1_01
```

Hold L1 and push the right stick: up is park -x, left is park -y (looking
down the park toward the sheds), up to 0.5 m/s. The robot turns to face the direction it walks. Let go of L1 and it
stops; teleop then publishes nothing, so an experiment can command the
robot. Button and axis numbers are in `ground_bringup/param/dualsense.yaml`;
to check them, watch which entry changes:

```bash
ros2 topic echo --field buttons /joy
```
