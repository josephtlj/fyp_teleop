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

Torque off is disabled for now (the console button and `POST /api/torque` without `"force": true`).
Twice, turning torque back on left most servos ignoring commands until the arm was power cycled.

Torque off makes the arm go limp, so support it first. Turning torque back on first commands the
current position, so the arm does not snap back to its last target. A servo resting just outside its
range (the elbow and wrist can read a few degrees below 0) is brought back in at the capped speed.

## Safety

Every move, from the console, the API or the ROS2 topics, goes through `fyp_arm/safety.py` with the
limits in `ros2/fyp_arm/config/safety.yaml`. A move that fails a check is refused with the reason.

| Layer | What it does | Default |
|---|---|---|
| Speed cap | Every move takes at least long enough to stay under the cap, whatever duration was asked for. Console sliders move at the Slider speed, up to the cap. Zero and Rest pose move at half | 50 deg/s |
| Jump guard | A command from a script or a ROS2 topic may not move a servo further than this from where it is now. Console sliders and the Zero and Rest pose are exempt, since a person is watching, but are still path checked | 30 deg |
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

## Teleop prototype

`fyp_arm/teleop.py` starts with the arm driver, in mode off. It reads IMU 1 (`/imu/upper_arm`) and works out the upper arm's heading in the horizontal plane and its elevation above the horizontal. When teleop starts, the current poses of both arms become the reference: a heading change turns the base by the same angle, and an elevation change moves the shoulder by the same angle (a higher arm means a smaller shoulder servo angle). Stopping and starting again works like a clutch.

The Arm Console's Teleop panel switches the mode:

| Mode | What happens |
|---|---|
| Preview | Targets are worked out and drawn as a translucent blue ghost arm over the real arm. The robot does not move. It starts from the real arm's pose, moved just inside the teleop range if the arm sagged past a limit |
| Teleop on | Targets go to `/arm/servo_command` and through every safety check |
| Teleop off | Nothing is sent and the arm holds |

Teleop turns itself off when a command is rejected, the stall stop trips, a pose or Hold is requested, or IMU 1's data stops for 0.3 s. Motion is smoothed (0.15 s), limited to 45 deg/s, and the base stays within ±75° of where it started. While the arm points within 15° of straight up or down the base holds, because its heading is not defined there. Gains, signs and limits are ROS parameters of the `teleop` node. Teleop on refuses to start while the base or shoulder is outside the teleop range, so a sagged arm cannot make it jump.

The shoulder servo angle equals the upper link's elevation toward the robot's front (0 is level and forward, 90 is upright, 150 in the rest pose leans back over the electronics board). Raising the arm lowers the servo angle, so from the rest pose the upper link rises toward upright. The same sign tips the link down toward the front once it is past upright.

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
Shoulder, elbow and wrist pitch are inverted (direction -1), checked against the real arm. Base,
wrist roll and gripper turn the same way as the model.

- Wrist roll covers servo 0 to 270, which is joint -90 to +180 degrees. The dashboard model
  (`ros2/fyp_monitor/urdf/dofbot_light.urdf`) allows that range. Yahboom's original stops at +-90.
- Gripper: servo 0 is fully open (joint 0) and servo 155 fully closed (1.57 rad), so the scale is
  0.58. Above 155 the servo squeezes harder, which the model shows as closed.
- The driver shows every joint within the model's limits, so the console and the dashboard agree.

## Bus findings (2026-12-18)

| Finding | Effect |
|---|---|
| Reading one servo takes about 4 ms, all six about 24 ms | The driver reads all six at 30 Hz |
| A write to servo N within about 10 ms after reading servo N is silently dropped. Other servos are not affected | Writes wait 15 ms after the last read |
| The first read after a write can return 0 | Treated as no reply, the last good value is kept |
| Arm_Lib rounds to whole degrees and returns None just outside 0 to 180 | The driver keeps raw resolution (about 0.08 deg), so servo 3 resting at -1 deg still reads |
| Separate commands to several servos sent back to back can be dropped (Zero pose moved only some joints) | A move of two to five servos is sent as one command for all six, the others at their current target |
| The earlier "write after read is dropped" problem with Arm_Lib also involved Yahboom's app using the bus at the same time | Only the driver uses the bus now |

## Known issues

| Issue | Seen | Status |
|---|---|---|
| Streaming small steps (20 commands a second) made reads of the moving servo fail about 20 times a second, because the first read of a servo just written can come back empty. Its measured angle then went up to 0.85 s without updating, and the jump guard, the stall stop and Hold worked from that old angle | 2026-12-28, base sweep at 30 deg/s blocked by the jump guard | Fixed: written servos are read last in each loop and read again after 5 ms if empty. Streaming now gives about 20 good readings a second with gaps under 0.2 s |
| Hold used the last measured angle, so after a stale reading it moved the base back about 20 degrees in 0.3 s | Same run | Fixed: a reading older than 0.2 s is replaced by the commanded target in Hold, the jump guard and move timing, and the stall stop skips a servo with no fresh reading |
