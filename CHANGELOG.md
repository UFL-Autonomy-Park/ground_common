# Changelog

The newest version is first.

## 1.0.0

One repository, the park frame, and a dead man's switch. Breaking: package,
topic and frame names change.

- **Monorepo.** The submodules minimal_startup_ground, holonomic_interpreter,
  emlid_interface and unitree_interfaces are merged in with their history
  (`git subtree`), each at its `main`.
- **Renamed:** minimal_startup_ground → `ground_bringup`.
- **The park frame.** `ground_bringup/param/park_frame.yaml`, the only copy,
  holds aero_common's origin and rotation. navsat_transform's datum is the
  park origin with yaw 0 (it was 29.628164, -82.360346, -0.6022, which
  rotated positions but not the IMU heading), so `odometry/global` is true
  east, north; its frame is `<namespace>/map` (it was `autonomy_park`).
- **New: `ground_cmd_interface`**, `autonomy_park/pose`, `twist` and TF, as
  aero_common's `aero_px4_interface` publishes them.
- **`holonomic_interpreter`** takes `autonomy_park/setpoint_velocity/cmd_vel`
  (`TwistStamped`, it was `cmd_vel_filtered`) and its heading from
  `autonomy_park/pose`; `origin_rotation` is gone.
- **New: `ground_sign_of_life`.** `unitree_velocity_interface` moves only while
  `/sign_of_life` arrives; `/estop` is gone.
- **New: `ground_teleop`**, the DualSense in the park frame (right stick up
  is -x, left is -y),
  L1 held to move. Tested only on the Go1.
