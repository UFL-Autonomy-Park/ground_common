# holonomic_interpreter
Converts holonomic cmd_vel inputs into non-holonomic commands using a PID controller. To be used for the ground team robots at the UF Autonomy Park

## Parameters
| Parameter Name | Type | Description | Default |
| -------- | ------- | ------- | ------- |
| `heading_kp` | double | Proportional gain for PID controller | 1.0 |
| `heading_ki` | double | Integral gain for PID controller | 0.0 |
| `heading_kd` | double | Derivative Gain for PID controller | 0.1 | 
| `max_lin_vel` | double | Saturates velocity setpoint at this value [m/s] | 0.5 |
| `control_loop_frequency` | int | Dictates update rate of non-holonomic_cmd_vel outputs [Hz] | 100 |


## Subscribers
| Topic Name | Type | Description |
| -------- | ------- | ------- |
| `autonomy_park/setpoint_velocity/cmd_vel` | `TwistStamped` | Desired velocity, Autonomy Park frame |
| `autonomy_park/pose` | `PoseStamped` | Heading, Autonomy Park frame (`ground_cmd_interface`) |
| `autonomy_park/twist` | `TwistStamped` | Yaw rate (`ground_cmd_interface`) |

## Publishers
| Topic Name | Type | Description |
| -------- | ------- | ------- |
| `cmd_vel` | `Twist` | Forward speed and yaw rate, body frame |

## Notes
Currently just a PD controller

## Gazebo simulation mode

The SITL experiments set the node's `simulation_mode` and `use_sim_time`
parameters to `true` to use the Gazebo motion shaper. It subscribes to
`holo_cmd_vel` (`Twist`) and `odom`
(`Odometry`), and publishes body-frame commands on `nonholo_cmd_vel`
(`Twist`). Use `origin_rotation:=0.0` when the odometry heading is already
expressed in park axes. The SITL launches remap these topics for each dog.

The simulation path limits forward acceleration and yaw rate, filters the
planar command, and stops on stale input or stalled simulator time. Its launch
parameters and motion-shaper tests come from the former standalone SITL
package. The default hardware mode continues to use the stamped park-frame
topics and PD control described above.

## Licenses

The [MIT license](LICENSE) applies to the original simulation code in
`src/motion_shaper.hpp` and `src/sim_motion_interpreter.hpp`, the simulation
launch and parameter files, and `test/test_motion_shaper.cpp`. The existing
interpreter source and its modifications use the repository's
[MPL-2.0 license](../LICENSE).

## TO-DO:
- Add integral term in controller
