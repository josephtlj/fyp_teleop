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

## Body calibration

`fyp_arm/body.py` starts with the arm driver. It reads all three boards and gives the upper arm's and the forearm's directions relative to the torso, so turning round does not move the robot. Nobody needs to measure their arm, and no board needs to be strapped on a particular way round, only firmly:

- **IMU 1, torso:** flat on the breastbone, about a hand's width below the notch at the base of the neck, with a strap around the chest just under the armpits. The breastbone turns with the shoulders (a belt board would miss a twist at the waist), and breathing only tilts it, which the body frame ignores.
- **IMU 2, upper arm:** on the outer side, 3 to 4 finger-widths above the point of the elbow, between the biceps and triceps, where the bone is closest to the skin. USB toward the elbow, because joint-mode teleop expects that.
- **IMU 3, forearm:** on the back of the forearm where a watch sits, just above the wrist bone. The end of the forearm turns fully when the forearm twists, so the twist can drive the robot's wrist roll, while bending the wrist does not move the board. Its button (for the gripper, later) is pressed with the other hand.

IMU 3 was first held in the hand like a remote. That measured the hand rather than the forearm, so bending the wrist showed up as forearm movement and could draw the elbow bent further than a real elbow goes. Strapping it to the forearm, as Škulj et al. (2021) and Fu et al. (2021) did, removes that.

Press **Calibrate** in the Arm Console and follow the three poses. Each gets a 10 s countdown, then waits until every board has held still (within 3°) for 1 s, giving up after 6 s:

| Pose | What to do | What it gives |
|---|---|---|
| 1 | Stand straight, facing the same way as the robot's front. Straight arm hanging down | From gravity: which board axis runs along the upper arm, which is up on the torso, and (forearm pointing down) which forearm board axis runs along the forearm |
| 2 | Straight arm forward at shoulder height, palm down. Body still | Forward (where the upper arm points), the torso board's forward axis, the forearm board axis along the forearm again, and zero twist |
| 3 | Hand on the belly button as if holding a joystick there: upper arm relaxed, elbow bent, wrist straight | The joystick pose, measured with the calibration from poses 1 and 2: the upper arm and forearm directions and the forearm twist there. Task space's reference |

The forearm board axis along the forearm is the mean of the two poses. The calibration is refused, and the previous one kept, if the upper arm was more than 25° from straight down in pose 1 or level in pose 2, the two poses disagree by more than 25° on the forearm axis (arm bent in one of them), the body moved more than 15° between the poses, or pose 3 does not look like a joystick pose (elbow bent less than 40° or more than 140°, or forearm more than 45° from level). A good calibration is saved to `~/colcon_ws/fyp_data/body_calibration.json` on the Pi (outside the repo, since it depends on how the boards are strapped) and loaded when the node starts. Redo it whenever a board is strapped on again. It also absorbs any constant heading difference between the boards' compasses. If the chest board later tilts more than 45° from how it was calibrated, the console warns that it has probably moved on its strap.

**Drifting boards.** Each board measures its gyro offset in the first second after it is switched on, so a board switched on while moving (for example while being strapped on) learns a wrong offset and keeps turning on its own. On 2027-01-02 IMU 2 drifted 15 to 28° a second this way while the arm was still (offset about 27 deg/s against 9 and 17 for the others), which made body calibration fail with "the upper arm board is still moving". The automatic gyro tracking cannot fix it on the body, because an arm is never still enough, and the compass cannot pull back a drift that fast. A gyro recalibration with the board lying on the table fixed it (new offset 3.8, -6.9, -3.8 deg/s, drift within 1.4°). The body node now warns, naming the board, when one board turns steadily (each of the last 4 s by a similar amount about a similar axis, faster than 2.5 deg/s) while the other two are still, for 2 s in a row. In offline tests it caught a 15 deg/s drift after about 6 s and stayed quiet for normal arm movement, a steady elbow bend and a 2 deg/s drift. The console's **Recalibrate a board's gyro** dropdown has a button for each board: lay the board flat, keep it still for 10 s, and press it. The driver writes the command to `~/colcon_ws/fyp_data/imu_cmd_<board>` (the folder the container shares with the Pi host), the IMU bridge sends it to the board and saves the result to `imu_gyrocal_<board>.json` beside it, and the console shows the new offset, or that the board moved and the old offset was kept. To avoid it, switch the boards on while they lie still, then strap them on.

Directions are in the body frame: x forward from the chest, y to the left, z up, the same axes as the robot's base. The frame turns with the torso about the vertical only, so leaning does not tilt it. The state on `/body/state` (shown in the console) has, for the upper arm and the forearm, the direction, azimuth (positive to the left) and elevation, plus the forearm's twist (zero with the palm down, positive clockwise as you look along it, like a key turned right, undefined within about 25° of straight up or down), the elbow bend (angle between the upper arm and the forearm), and the torso's turn since calibrating and its lean.

The console's 3D view poses a grey mannequin (three.js's Xbot, loaded from the jsDelivr CDN) from these directions, on the robot's right and facing the same way. Its legs and hips are hidden by removing the parts of the mesh that move with them, so the arms stay whole wherever they point, and its waist sits on the grid (1.2 m across in 5 cm squares, lines along forward and sideways), level with the robot's base, so a straight arm can be checked against the lines. A hanging arm passes through the grid. The free arm hangs at the side. If the model cannot be downloaded, a stick figure is drawn instead. It is only a picture: the arm model that turns the directions into a gripper target is the next step. The method follows Škulj et al. (2021), who also calibrate without tools from a few poses (see `docs/literature.md`). The difference is that the forward direction here comes from the arm in pose 2 rather than from turning and bowing the torso.

## Teleop

`fyp_arm/teleop.py` starts with the arm driver, in mode off, and runs fifty times a second. The Arm Console's Teleop panel chooses the mapping and the mode.

**Task space (default).** The gripper follows the operator's hand like a crane hook. The body node's upper arm and forearm directions, with typical lengths (shoulder to elbow 30 cm, elbow to the middle of the palm 35 cm), give the palm's position relative to the shoulder. The forearm board sits above the wrist and cannot see the wrist bend, so the hand is taken as straight on from the forearm, as it is when holding a joystick. The reference is the joystick pose from calibration pose 3 (hand on the belly button), like a cockpit joystick: with the hand there the gripper is where the real arm sits in its rest pose (worked out from `rest_deg` in the calibration file, about 10 cm in front of the base axis and 17 cm up, tilted 30° down), and it moves by the hand's movement away from there times 0.4 (the `scale` parameter), in the same directions: forward, left and up for the operator are forward, left and up for the robot. The belly stops the hand going back just as the rest pose is as far back as the arm folds, so the operator feels the robot's limit: from rest the gripper can move about 20 cm forward, 15 cm up, 10 cm down and 20 cm to each side, and not at all back. A live start from rest also does not move the arm. To make the rest pose reachable, task space keeps the joints only 0.5° inside their limits (the rest pose has the elbow and wrist pitch at their limits), lets the elbow bend its full 90°, and counts a target within 3 mm as reached. The driver's safety layer still checks every live move. The `ready` parameter set to `xyz` uses `ready_xyz` instead. An arm hanging at the side leaves little room to move down, which is why the reference is the joystick pose rather than wherever the hand was when Preview was pressed (the first version, still available with the `reference` parameter set to `start`). Live teleop will refuse to start unless the hand is within 8 cm of the joystick position, so the arm cannot jump. Twisting the forearm turns the wrist roll by the same angle, with the roll servo at the centre of its range (90) at the joystick pose's twist. The gripper does not open or close yet.

`fyp_arm/arm_model.py` does the inverse kinematics from the URDF's dimensions (shoulder pivot 12.6 cm above the base plate, 8.3 cm upper link, 8.3 cm forearm link, 14.6 cm from the wrist pivot to the gripping point). The base turns toward the target, and the shoulder, elbow and wrist pitch solve the rest in the arm's vertical plane, with the elbow bending forward and staying above the line from the shoulder to the wrist. With five joints the gripper's tilt can be chosen but not its heading, so only the position follows the operator, as in Wang et al. (2020) (see `docs/literature.md`). The tilt is chosen automatically: level if possible, otherwise the tilt nearest the current one (1° steps) that reaches the target, easing back toward level at up to 30 deg/s. A fixed tilt leaves the arm very little room, because the elbow servo turns only 90° each way from straight: over the arm's vertical plane, a level gripper reaches 148 cm², one pointing straight down 7 cm², and a tilt free between 90° down and 30° up 634 cm². A target out of reach is moved to the nearest point the arm can reach (gripping point at least 3 cm above the base plate and 6 cm out from the base axis, every joint 0.5° inside its limits), and the console's orange ball shows the target itself so the gap is visible. The console also draws the reach as a translucent teal shell (**Show reach** turns it off): the teleop node works out, with the same solver and limits on a 5 mm grid, the nearest and furthest reachable distance from the base axis at each height (one unbroken span at every height), sends the outline on `/teleop/workspace`, and the console spins it around the base over the base's ±85°. It runs in a background thread when the node starts (a few seconds on the Pi) and again when task space starts after the calibration file has changed. It reaches from 3 cm to about 36 cm above the base plate and up to 31 cm out from the base axis, with a hollow near the base where the arm cannot fold back far enough.

**Joint mode.** The first prototype. The upper arm board (`/imu/upper_arm`) alone drives the base (heading change) and the shoulder (elevation change), each by the same angle, with the USB port toward the elbow. It does not use the body calibration yet, so turning the body also swings the base. While the arm points within 15° of straight up or down the base holds, because its heading is not defined there. The shoulder servo angle equals the upper link's elevation toward the robot's front (0 is level and forward, 90 is upright, 150 in the rest pose leans back over the electronics board), so raising the arm lowers the servo angle.

| Mode | What happens |
|---|---|
| Preview | Targets are worked out and drawn as a translucent blue ghost arm over the real arm. The robot does not move. No speed cap and only 0.03 s of smoothing, so the ghost keeps up with the operator |
| Teleop on | Targets go to `/arm/servo_command` and through every safety check, smoothed (0.15 s) and limited to 45 deg/s. **Switched off for now** (`allow_live` is false): both the teleop node and the driver refuse it, and the console's button is disabled |
| Teleop off | Nothing is sent and the arm holds |

Starting again works like a clutch: the current poses become the new reference. Teleop turns itself off when a command is rejected, the stall stop trips, a pose or Hold is requested, or its data stops for 0.3 s. Gains, signs, limits, the scale and the ready point are ROS parameters of the `teleop` node. The console asks for the state about 30 times a second, and the body node and teleop node both run at 50 Hz, so the ghost lags the operator by roughly the Bluetooth delay plus up to about 70 ms.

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
