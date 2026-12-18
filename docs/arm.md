# Arm control, sync and calibration

The `fyp_arm` package drives the DOFBOT directly over I2C (expansion board at 0x15, the same
protocol as Yahboom's Arm_Lib) and publishes the arm's measured joint angles. It starts with the
dashboard (`tools/monitor.sh start`, also run at boot by the `fyp-monitor` service).

## Arm Console

http://yahboom.local:8081

- A live 3D model that follows the real arm (servo angles read 30 times a second)
- Torque on and off, Hold here, Zero pose (arm straight up) and Rest pose (Yahboom's fold)
- A slider per servo, at an adjustable speed
- Calibration: each joint's zero, direction (Invert) and limits, saved to
  `ros2/fyp_arm/config/arm_calibration.yaml`

Torque off makes the arm go limp, so support it first. Turning torque back on first commands the
current position, so the arm does not snap back to its last target.

## Ownership of the arm

Only one program may use the arm. `tools/monitor.sh start` stops Yahboom's `YahboomArm.pyc` and
creates `~/colcon_ws/.fyp_arm_owns_arm`, which stops the container's `.bashrc` from restarting it
in new shells. `tools/monitor.sh yahboom` hands the arm back to Yahboom's app.

## ROS2 interface

| Name | Type | Notes |
|---|---|---|
| `/joint_states` | sensor_msgs/JointState | Measured, every URDF joint including the gripper linkage |
| `/arm/servo_angles` | sensor_msgs/JointState | Measured servo angles in degrees, `servo1` to `servo6` |
| `/arm/status` | diagnostic_msgs/DiagnosticArray | Torque and read success per servo, 1 Hz |
| `/arm/joint_command` | sensor_msgs/JointState (in) | Target URDF joint angles in rad, any subset |
| `/arm/servo_command` | sensor_msgs/JointState (in) | Target servo angles in degrees |
| `/arm/set_torque` | std_srvs/SetBool | |
| `/arm/home`, `/arm/rest`, `/arm/hold` | std_srvs/Trigger | |

Commands are clamped to each servo's limits. Without a duration, a move takes long enough to keep
every servo under `speed_dps` (90 deg/s by default).

## Calibration model

`joint_rad = direction * scale * (servo_deg - zero_deg) * pi / 180`

Servo degrees follow Arm_Lib: servos 1 to 4 and 6 cover 0 to 180, servo 5 covers 0 to 270, and
servos 2, 3 and 4 are mirrored. The defaults assume servo 90 is the URDF zero for joints 1 to 5.

## Bus findings (2026-12-18)

| Finding | Effect |
|---|---|
| Reading one servo takes about 4 ms, all six about 24 ms | The driver reads all six at 30 Hz |
| A write to servo N within about 10 ms after reading servo N is silently dropped. Other servos are not affected | Writes wait 15 ms after the last read |
| The first read after a write can return 0 | Treated as no reply, the last good value is kept |
| Arm_Lib rounds to whole degrees and returns None just outside 0 to 180 | The driver keeps raw resolution (about 0.08 deg), so servo 3 resting at -1 deg still reads |
| The earlier "write after read is dropped" problem with Arm_Lib also involved Yahboom's app using the bus at the same time | Only the driver uses the bus now |
