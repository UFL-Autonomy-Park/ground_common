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

## TO-DO:
- Add integral term in controller