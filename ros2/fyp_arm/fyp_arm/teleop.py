"""Teleop: the operator's arm drives the DOFBOT, in one of two mappings.

task (default)  Task space, like a crane operator moving the hook. The body node's upper arm and
                forearm directions give the position of the middle of the operator's palm relative to
                the shoulder. The joystick pose from the body calibration (hand in front of the belly
                button) is the reference: with the hand there the gripper is at a ready point in front
                of the robot, and the gripper moves by the hand's movement away from it times scale, in
                the same directions (forward, left, up). So the reference does not depend on the pose
                at the start, and a live start is refused unless the hand is within start_radius of
                the joystick pose, so the arm cannot jump. The ready point is the rest pose by default
                (ready set to rest), and the joystick pose is the hand on the belly button, so the belly
                stops the hand where the rest pose stops the arm. With reference set to start, the hand's
                position at the start is the reference instead, as in the first version. The inverse
                kinematics in arm_model.py turns that into the base, shoulder, elbow and wrist pitch.
                The gripper prefers to stay level, and tilts only as far as a target needs, because a
                fixed tilt leaves the arm very little room. A target out of reach is moved to the
                nearest reachable point. Twisting the forearm turns the wrist roll by the same angle,
                from the centre of its range at the joystick pose's twist.
joint           The first prototype. The upper arm board alone drives the base (heading change) and
                the shoulder (elevation change), each by the same angle. It does not use the body
                calibration yet.

Modes, set on /teleop/mode (std_msgs/String):
  off      nothing is computed or sent
  preview  targets are computed and reported on /teleop/status, but the arm is not moved. Preview
           has no speed cap and almost no smoothing, so the ghost arm keeps up with the operator.
  on       targets are sent to the arm driver on /arm/servo_command, where every command still goes
           through its safety checks (speed cap, jump guard, keep-out, stall stop). Refused while
           allow_live is false, which it is until the preview has been tested.
A start can choose the mapping, as preview:task or preview:joint. Without it the last one is used.
Starting again works like a clutch: the current poses become the new reference.

Teleop stops itself (mode off) if its data stops for stale_s.

Status, on /teleop/status (std_msgs/String, JSON) fifty times a second, including imu_age_ms: how old the
latest board sample was when the targets were worked out, measured from when the Pi received it.

Workspace, on /teleop/workspace (std_msgs/String, JSON, kept for late subscribers): where task space can put
the gripping point, worked out with the same solver and limits. It is the same for every base angle, so it
is sent as the outline of the reachable area in the arm's vertical plane (profile, [r, z] in metres from the
base axis and the base plate) and the base's range (yaw_deg), for the Arm Console to draw. Worked out in the
background after the node starts, and again when task space starts after the calibration file has changed.
"""
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from fyp_arm.arm_model import JOINTS, ServoMap, fk, human_hand, ik

BASE, SHOULDER, ELBOW, WRIST, ROLL = 1, 2, 3, 4, 5
ARM = {"arm1_Joint": BASE, "arm2_Joint": SHOULDER, "arm3_Joint": ELBOW, "arm4_Joint": WRIST}


def qrot(q, v):
    """Rotates v by the unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    # v + 2 w (u x v) + 2 u x (u x v), with u = (x, y, z)
    cx, cy, cz = y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0]
    return (v[0] + 2 * (w * cx + y * cz - z * cy),
            v[1] + 2 * (w * cy + z * cx - x * cz),
            v[2] + 2 * (w * cz + x * cy - y * cx))


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop")
        p = self.declare_parameter
        self.mapping = p("mapping", "task").value
        self.allow_live = p("allow_live", False).value
        self.rate = p("rate_hz", 50.0).value
        self.stale_s = p("stale_s", 0.3).value
        self.calibration_file = p("calibration_file", "").value
        self.limit_margin = p("limit_margin_deg", 5.0).value
        # Smoothing time constant and speed cap: light in preview so the ghost keeps up, firmer when live.
        self.smooth = {"preview": p("preview_smooth_s", 0.03).value, "on": p("smooth_s", 0.15).value}
        self.max_speed = p("max_speed_dps", 45.0).value  # live only
        self.deadband = p("deadband_deg", 0.5).value  # live only: changes smaller than this are not sent
        # Task space
        self.scale = p("scale", 0.4).value  # gripper movement per metre of wrist movement
        # Where the gripper is with the hand at the joystick pose: the rest pose (default), or a point (m).
        self.ready_pose = p("ready", "rest").value
        self.ready_xyz = tuple(p("ready_xyz", [0.20, 0.0, 0.20]).value)
        self.ready = self.ready_xyz
        # Task space keeps the joints only this far inside their limits, so the rest pose (elbow and wrist
        # pitch at their limits) is reachable. The driver's safety layer still checks every live move.
        self.task_margin = p("task_limit_margin_deg", 0.5).value
        self.pitch_pref = p("gripper_pitch_deg", 0.0).value  # preferred tilt, 0 level, -90 straight down
        self.pitch_range = tuple(p("gripper_pitch_range_deg", [-90.0, 30.0]).value)
        self.pitch_return = p("pitch_return_dps", 30.0).value  # how fast the tilt eases back to preferred
        self.z_min = p("z_min", 0.03).value  # lowest gripping point above the base plate (m)
        self.r_min = p("r_min", 0.06).value  # closest gripping point to the base axis (m)
        self.elbow_max = p("elbow_max_deg", 90.0).value
        self.roll_sign = p("roll_sign", 1.0).value
        self.l_upper = p("upper_arm_m", 0.30).value  # shoulder to elbow
        self.l_hand = p("hand_m", 0.35).value  # elbow to the middle of the palm
        self.reference = p("reference", "joystick").value  # or start: the hand's position at the start
        self.start_radius = p("start_radius_m", 0.08).value  # live start: hand this close to the joystick pose
        self.roll_centre = p("roll_centre_deg", 90.0).value  # wrist roll servo at the joystick pose's twist
        # Joint mode
        self.imu_topic = p("imu_topic", "/imu/upper_arm").value
        self.arm_axis = list(p("arm_axis", [1.0, 0.0, 0.0]).value)  # USB port toward the elbow
        self.base_gain = p("base_gain", 1.0).value
        self.shoulder_gain = p("shoulder_gain", 1.0).value
        self.base_sign = p("base_sign", 1.0).value
        self.shoulder_sign = p("shoulder_sign", -1.0).value
        self.base_range = p("base_range_deg", 75.0).value
        self.vertical_deg = p("vertical_deg", 75.0).value

        self.mode = "off"
        self.active = None  # mapping in use since the last start
        self.message = "Off"
        self.q = None
        self.q_time = self.q_stamp = 0.0
        self.body = None
        self.body_time = 0.0
        self.servos = {}
        self.limits = {s: (0.0, 180.0) for s in range(1, 6)}
        self.servo_map = None
        self.ref = None
        self.filtered = None
        self.sent = None
        self.task = {}  # latest task space results, for the status
        self.heading = self.elevation = None

        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, "/body/state", self.on_body, 10)
        self.create_subscription(JointState, "/arm/servo_angles", self.on_servos, 10)
        self.create_subscription(String, "/teleop/mode", self.on_mode, 10)
        self.create_subscription(String, "/teleop/limits", self.on_limits, 10)
        self.cmd_pub = self.create_publisher(JointState, "/arm/servo_command", 10)
        self.status_pub = self.create_publisher(String, "/teleop/status", 10)
        self.workspace_pub = self.create_publisher(
            String, "/teleop/workspace", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / self.rate, self.tick)
        self.workspace_timer = self.create_timer(2.0, self.first_workspace)

    # Inputs ---------------------------------------------------------------------------------------
    def on_imu(self, msg):
        o = msg.orientation
        self.q = (o.w, o.x, o.y, o.z)
        self.q_time = time.monotonic()
        self.q_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_body(self, msg):
        self.body = json.loads(msg.data)
        self.body_time = time.monotonic()

    def on_servos(self, msg):
        self.servos = {int(n.replace("servo", "")): d for n, d in zip(msg.name, msg.position) if n.startswith("servo")}

    def on_limits(self, msg):
        # {"1": [min, max], ...} from the arm driver's calibration
        for k, v in json.loads(msg.data).items():
            self.limits[int(k)] = (float(v[0]), float(v[1]))

    def imu_fresh(self):
        return self.q is not None and time.monotonic() - self.q_time < self.stale_s

    def body_fresh(self):
        b = self.body
        return (b is not None and time.monotonic() - self.body_time < self.stale_s and b.get("calibrated")
                and "upper_arm" in b and "forearm" in b)

    def clamp(self, servo, deg, margin=None):
        lo, hi = self.limits[servo]
        m = self.limit_margin if margin is None else margin
        return max(lo + m, min(hi - m, deg))

    # Starting and stopping ------------------------------------------------------------------------
    def on_mode(self, msg):
        mode, _, mapping = msg.data.strip().partition(":")
        if mapping in ("task", "joint"):
            self.mapping = mapping
        if mode not in ("off", "preview", "on"):
            self.get_logger().warn(f"unknown teleop mode {mode}")
            return
        if mode == "off":
            self.stop("Off")
            return
        if mode == "on" and not self.allow_live:
            self.stop("Live teleop is switched off for now, only Preview is available")
            return
        if any(s not in self.servos for s in (BASE, SHOULDER, ROLL)):
            self.stop("The arm's position is not known yet, so teleop did not start")
            return
        started = self.start_task(mode) if self.mapping == "task" else self.start_joint(mode)
        if started:
            self.mode, self.active = mode, self.mapping
            self.sent = dict(self.filtered)
            self.message = ("Preview: the arm does not move" if mode == "preview" else "Teleop on") + \
                f" ({'task space' if self.active == 'task' else 'joint mode'})"
            self.get_logger().info(self.message)

    def start_task(self, mode):
        if not self.body_fresh():
            self.stop("Calibrate the body first (Body calibration panel), with all three boards streaming")
            return False
        try:
            self.servo_map = ServoMap(self.calibration_file)
        except (OSError, KeyError, TypeError) as e:
            self.stop(f"Could not read the arm calibration: {e}")
            return False
        self.update_workspace()
        start_pitch, roll_centre = self.pitch_pref, self.roll_centre
        if self.ready_pose == "rest":
            # The gripper starts where the real arm sits at rest, so a live start does not move it, and the
            # rest pose is as far back as task space goes, like the operator's belly for the hand.
            self.ready, start_pitch = fk(self.servo_map.rest_joints())
            roll_centre = self.servo_map.rest[ROLL - 1]
        else:
            self.ready = self.ready_xyz
        b = self.body
        hand = human_hand(b["upper_arm"]["dir"], b["forearm"]["dir"], self.l_upper, self.l_hand)
        stick = b.get("joystick")
        if self.reference == "joystick" and stick:
            home = human_hand(stick["upper_arm"], stick["forearm"], self.l_upper, self.l_hand)
            self.ref = {"hand": home, "roll": stick.get("roll"), "roll_servo": roll_centre}
            away = math.dist(hand, home)
            if mode == "on" and away > self.start_radius:
                self.stop(f"Your hand is {away * 100:.0f} cm from the joystick position. Put it on your belly "
                          "button to start")
                return False
        else:
            self.ref = {"hand": hand, "roll": b["forearm"].get("roll"), "roll_servo": self.servos[ROLL]}
        self.ref.update(pitch=start_pitch, yaw=0.0)
        targets, info = self.solve_task(self.ready, start_pitch)
        self.ref["pitch"] = info["pitch"]
        if mode == "on" and info["moved"]:
            self.stop("The ready point is out of reach with the current limits, so teleop did not start")
            return False
        targets[ROLL] = self.clamp(ROLL, self.ref["roll_servo"])
        self.filtered = targets
        self.task = info
        return True

    def start_joint(self, mode):
        if not self.imu_fresh():
            self.stop("No data from the upper arm board, so teleop did not start")
            return False
        heading, elevation = self.direction()
        if abs(elevation) > self.vertical_deg:
            self.stop("Raise your arm toward the robot first: it points too close to straight up or down to start")
            return False
        b0, s0 = self.servos[BASE], self.servos[SHOULDER]
        inside = (b0, s0) == (self.clamp(BASE, b0), self.clamp(SHOULDER, s0))
        if mode == "on" and not inside:
            self.stop("The base or shoulder is outside the teleop range, so teleop did not start. "
                      "Move the arm to a pose first")
            return False
        # The ghost starts inside the range, so it follows straight away even when the real arm has
        # sagged past a limit while the power was off.
        b0, s0 = self.clamp(BASE, b0), self.clamp(SHOULDER, s0)
        self.ref = (heading, elevation, b0, s0)
        self.filtered = {BASE: b0, SHOULDER: s0}
        return True

    def stop(self, message):
        self.mode = "off"
        self.message = message
        self.ref = None
        self.task = {}
        self.get_logger().info(message)

    # Task space -----------------------------------------------------------------------------------
    def pitch_result(self, target, pitch, yaw_hint=0.0, servo_map=None):
        """(ok, servo targets, info) for one gripper tilt: ok if the target is reached within every
        joint's limits and above the lowest allowed height."""
        m = servo_map or self.servo_map
        q, moved = ik(target, pitch, self.z_min, self.r_min, self.elbow_max, yaw_hint)
        servo = {ARM[n]: m.to_deg(n, q[n]) for n in JOINTS}
        clamped = {s: self.clamp(s, d, self.task_margin) for s, d in servo.items()}
        reach, tilt = fk({n: m.to_rad(n, clamped[ARM[n]]) for n in JOINTS})
        miss = math.dist(reach, target)
        # Reached if within 3 mm once the joints are inside their limits (the rest pose, right at the
        # elbow and wrist limits, comes out about 1 mm off with the task margin).
        ok = miss < 0.003 and reach[2] >= self.z_min - 0.005
        return ok, clamped, {"target": target, "reach": reach, "pitch": tilt, "moved": not ok,
                             "yaw": q["arm1_Joint"], "miss_m": miss}

    def solve_task(self, target, pitch_prev):
        """Servo targets {servo: deg} for a gripper target, choosing the gripper tilt. It eases back
        toward the preferred tilt when it can, otherwise it takes the tilt nearest the previous one
        (1 degree steps, so it changes smoothly) that reaches the target. If none does, the tilt
        that comes closest."""
        lo, hi = self.pitch_range
        toward = 1.0 if self.pitch_pref > pitch_prev else -1.0
        back = pitch_prev + toward * min(self.pitch_return / self.rate, abs(self.pitch_pref - pitch_prev))
        candidates = [back, pitch_prev]
        for k in range(1, int(hi - lo) + 1):
            candidates += [pitch_prev + toward * k, pitch_prev - toward * k]
        best = None
        for pitch in candidates:
            if not lo <= pitch <= hi:
                continue
            ok, servos, info = self.pitch_result(target, pitch, self.ref["yaw"])
            if ok:
                return servos, info
            if best is None or info["miss_m"] < best[1]["miss_m"]:
                best = (servos, info)
        return best

    def tick_task(self):
        if not self.body_fresh():
            self.stop("Teleop stopped: no body data (check the boards and the body calibration)")
            return None
        b = self.body
        hand = human_hand(b["upper_arm"]["dir"], b["forearm"]["dir"], self.l_upper, self.l_hand)
        moved = [h - h0 for h, h0 in zip(hand, self.ref["hand"])]
        target = tuple(r + self.scale * d for r, d in zip(self.ready, moved))
        raw, info = self.solve_task(target, self.ref["pitch"])
        self.ref["pitch"], self.ref["yaw"] = info["pitch"], info["yaw"]
        roll, roll0 = b["forearm"].get("roll"), self.ref["roll"]
        if roll is not None and roll0 is not None:
            raw[ROLL] = self.clamp(ROLL, self.ref["roll_servo"] + self.roll_sign * wrap(roll - roll0))
        else:
            raw[ROLL] = self.filtered[ROLL]  # twist is not defined with the forearm pointing up or down
        info["hand_moved"] = moved
        self.task = info
        return raw

    def first_workspace(self):
        self.workspace_timer.cancel()
        self.update_workspace()

    def update_workspace(self):
        """Works out the workspace in a background thread (it takes a few seconds on the Pi, which would
        otherwise stall teleop) if the calibration file has changed since it was last worked out."""
        try:
            mtime = os.path.getmtime(self.calibration_file)
            servo_map = ServoMap(self.calibration_file)
        except (OSError, KeyError, TypeError) as e:
            self.get_logger().warn(f"no workspace: could not read the arm calibration: {e}")
            return
        if mtime == getattr(self, "workspace_mtime", None):
            return
        self.workspace_mtime = mtime
        threading.Thread(target=self.publish_workspace, args=(servo_map,), daemon=True).start()

    def publish_workspace(self, servo_map, step=0.005):
        """Outline of where task space can put the gripping point, in the arm's vertical plane: for each
        height, the nearest and furthest reachable distance from the base axis (each height's reachable
        distances form one unbroken span). Tilts are tried in 5 degree steps."""
        spans = []
        for zi in range(int(0.45 / step) + 1):
            z = zi * step
            hit = [ri * step for ri in range(int(0.4 / step) + 1)
                   if any(self.pitch_result((ri * step, 0.0, z), p, servo_map=servo_map)[0]
                          for p in range(int(self.pitch_range[0]), int(self.pitch_range[1]) + 1, 5))]
            if hit:
                spans.append((z, hit[0], hit[-1]))
        if not spans:
            return
        profile = [[r_max, z] for z, _, r_max in spans] + [[r_min, z] for z, r_min, _ in reversed(spans)]
        m = servo_map
        yaws = sorted(math.degrees(m.to_rad("arm1_Joint", self.clamp(BASE, d))) for d in (0.0, 180.0))
        msg = String()
        msg.data = json.dumps({"profile": [[round(r, 4), round(z, 4)] for r, z in profile], "yaw_deg": yaws,
                               "z_min": self.z_min, "r_min": self.r_min})
        self.workspace_pub.publish(msg)

    # Joint mode -----------------------------------------------------------------------------------
    def direction(self):
        """(heading, elevation) of the upper arm in degrees. Heading grows counterclockwise seen from above."""
        v = qrot(self.q, self.arm_axis)
        n = math.sqrt(sum(c * c for c in v)) or 1.0
        x, y, z = (c / n for c in v)
        return math.degrees(math.atan2(y, x)), math.degrees(math.asin(max(-1.0, min(1.0, z))))

    def tick_joint(self):
        if not self.imu_fresh():
            self.stop("Teleop stopped: no data from the upper arm board")
            return None
        h0, e0, b0, s0 = self.ref
        raw = dict(self.filtered)
        if abs(self.elevation) <= self.vertical_deg:
            dh = max(-self.base_range, min(self.base_range, wrap(self.heading - h0)))
            raw[BASE] = self.clamp(BASE, b0 + self.base_sign * self.base_gain * dh)
        raw[SHOULDER] = self.clamp(SHOULDER, s0 + self.shoulder_sign * self.shoulder_gain * (self.elevation - e0))
        return raw

    # Loop -----------------------------------------------------------------------------------------
    def tick(self):
        if self.q is not None:
            self.heading, self.elevation = self.direction()
        if self.mode != "off":
            raw = self.tick_task() if self.active == "task" else self.tick_joint()
            if raw is not None:
                self.follow(raw)
        self.publish_status()

    def follow(self, raw):
        dt = 1.0 / self.rate
        alpha = dt / (self.smooth[self.mode] + dt)
        step = self.max_speed * dt if self.mode == "on" else float("inf")
        for s, d in raw.items():
            change = alpha * (d - self.filtered[s])
            self.filtered[s] += max(-step, min(step, change))
        if self.mode != "on":
            return
        out = {s: d for s, d in self.filtered.items() if abs(d - self.sent[s]) >= self.deadband}
        if not out:
            return
        msg = JointState()
        msg.name = [f"servo{s}" for s in out]
        msg.position = [float(d) for d in out.values()]
        self.cmd_pub.publish(msg)
        self.sent.update(out)

    def publish_status(self):
        stamp = self.q_stamp
        age = (time.time() - stamp) * 1000 if stamp else None
        status = {"mode": self.mode, "message": self.message, "mapping": self.mapping, "active": self.active,
                  "allow_live": self.allow_live, "board_ok": self.imu_fresh(),
                  "body_ok": bool(self.body_fresh()), "heading": self.heading, "elevation": self.elevation,
                  "imu_age_ms": round(age) if age is not None else None}
        if self.mode != "off" and self.filtered:
            status["targets"] = {str(s): round(d, 1) for s, d in self.filtered.items()}
            if self.active == "joint" and self.ref is not None:
                status.update(heading_change=wrap(self.heading - self.ref[0]),
                              elevation_change=self.elevation - self.ref[1])
            if self.active == "task" and self.task:
                t = self.task
                status["task"] = {"target": [round(v, 4) for v in t["target"]],
                                  "reach": [round(v, 4) for v in t["reach"]],
                                  "pitch": round(t["pitch"], 1), "moved": t["moved"],
                                  "miss_mm": round(t["miss_m"] * 1000),
                                  "hand_moved": [round(v, 4) for v in t.get("hand_moved", (0, 0, 0))],
                                  "scale": self.scale, "reference": self.reference}
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
