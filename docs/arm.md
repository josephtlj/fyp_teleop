# Arm control, sync and calibration

The `fyp_arm` package drives the DOFBOT directly over I2C (expansion board at 0x15, the same
protocol as Yahboom's Arm_Lib) and publishes the arm's measured joint angles. It starts with the
dashboard (`tools/monitor.sh start`, also run at boot by the `fyp-monitor` service).

## Arm Console

http://yahboom.local:8081

- A live 3D model that follows the real arm (servo angles read 30 times a second)
- Torque on and off, Hold here, Zero pose (arm straight up) and Rest pose (Yahboom's fold)
- A slider per servo, at an adjustable speed up to the safety cap
- A Clearance indicator: the smallest gap between the arm and the table or base, green, amber
  under twice the margin, red under the margin
- Calibration: each joint's zero, direction (Invert) and limits, saved to
  `ros2/fyp_arm/config/arm_calibration.yaml`

Torque off makes the arm go limp, so support it first. Turning torque back on first commands the
current position, so the arm does not snap back to its last target. A servo resting just outside its
range (the elbow and wrist can read a few degrees below 0) is brought back in at the capped speed.

## Safety

Every move, from the console, the API or the ROS2 topics, goes through `fyp_arm/safety.py` with the
limits in `ros2/fyp_arm/config/safety.yaml`. A move that fails a check is refused with the reason.

| Layer | What it does | Default |
|---|---|---|
| Speed cap | Every move takes at least long enough to stay under the cap, whatever duration was asked for. Zero and Rest pose move at half | 30 deg/s |
| Jump guard | A direct command may not move a servo further than this from where it is now. Zero and Rest pose are exempt but still path checked | 30 deg |
| Keep-out zones | Before a move, the arm's elbow, forearm, wrist, camera and gripper are placed with the URDF along the whole path (every 2 deg). The move is refused if any part would come within the margin of the table, the base or electronics board (a height map of the base mesh), or a keep-out box | 15 mm |
| Way out | A move that starts inside the margin is allowed only if the gap never shrinks, so the arm can be moved out but not further in | |
| Stall stop | If a joint stays more than `stall_deg` behind where it should be for `stall_s`, the whole move stops and the arm holds where it is. The gripper is left out, since it stops short on purpose when it grips | 8 deg, 0.6 s |

Add a keep-out box for anything near the arm, for example a wall, in base_link metres (x towards
the gripper side, z up, table at z -0.012):

```yaml
keep_out_boxes:
  - {name: wall, min: [0.25, -0.5, -0.02], max: [0.30, 0.5, 0.5]}
```

`POST /api/check {"servos": {...}}` (or `"dry_run": true` on `/api/servo`) runs every check and
returns the planned targets and duration without moving the arm. Scripts should dry run first.

Limits of the model: link thickness is approximated by spheres of 20 to 30 mm, the arm is not
checked against itself, and the table is assumed flat at the base's suction cups.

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

Commands are clamped to each servo's limits and then checked as described under Safety. A rejected
topic command is logged as a warning.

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
