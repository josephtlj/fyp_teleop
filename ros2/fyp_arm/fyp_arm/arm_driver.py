"""Drives the DOFBOT and publishes its measured joint angles, so the model in the dashboard follows the
real arm. This node must be the only program using the arm (stop Yahboom's YahboomArm.pyc first).

Topics:
  /joint_states        sensor_msgs/JointState, measured, every URDF joint (gripper links included)
  /arm/servo_angles    sensor_msgs/JointState, measured servo angles in degrees (servo1 to servo6)
  /arm/status          diagnostic_msgs/DiagnosticArray at 1 Hz
  /arm/joint_command   sensor_msgs/JointState in, target URDF joint angles in rad (any subset)
  /arm/servo_command   sensor_msgs/JointState in, target servo angles in degrees (servo1 to servo6)
  /teleop/mode         std_msgs/String out, off/preview/on for the teleop node, with :task or :joint to
                       choose the mapping when starting (preview:task). Set to off whenever a
                       teleop command is rejected, the stall stop trips, or a pose or Hold is requested
  /teleop/limits       std_msgs/String out, JSON joint limits for the teleop node, every second
  /teleop/status       std_msgs/String in, JSON status from the teleop node, shown in the Arm Console
  /teleop/workspace    std_msgs/String in, JSON outline of task space's reach, served on /api/workspace
  /body/command        std_msgs/String out, calibrate or cancel for the body node
  /body/state          std_msgs/String in, JSON state of the body node, shown in the Arm Console
Services:
  /arm/set_torque (std_srvs/SetBool), /arm/home, /arm/rest, /arm/hold (std_srvs/Trigger)
The Arm Console web page and its JSON API are served on http_port (default 8081).

Every move goes through the checks in safety.py (limits in config/safety.yaml): a speed cap, a limit on
how far one command may jump, a path check against the table, the base and keep-out boxes, and a stall
stop that holds the arm if a joint falls behind where it should be.
"""
import json
import math
import os
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from fyp_arm.dofbot_bus import DofbotBus, in_range
from fyp_arm.safety import Safety

# IMU board of each body segment, as in fyp_imu_bridge's config, and the folder shared with the Pi host
# where the IMU bridge picks up commands for each board and leaves gyro recalibration results.
BOARDS = {"torso": 1, "upper_arm": 2, "forearm": 3}
SHARED_DATA = "/root/colcon_ws/fyp_data"
GYROCAL_S = 10.0  # how long the boards measure during a gyro recalibration

SERVOS = range(1, 7)
ARM_SERVOS = range(1, 6)
ROLES = {1: "Base rotation", 2: "Shoulder", 3: "Elbow", 4: "Wrist pitch", 5: "Wrist roll", 6: "Gripper"}
CALIBRATION_HEADER = """\
# How each servo angle (Arm_Lib degrees) maps to its URDF joint angle:
#   joint_rad = direction * scale * (servo_deg - zero_deg) * pi / 180
# zero_deg is the servo angle at which the joint matches the URDF zero pose (arm straight up).
# min_deg and max_deg are the commanded limits. The Arm Console edits and saves this file.
"""


# Folded like the rest pose, with the wrist pitch levelling the gripper link. The gripper is
# closed (150) so a board can be tied to it.
IMU_POSE_DEFAULT = [90.0, 150.0, 0.0, 30.0, 90.0, 150.0]


# A reading older than this is out of date: the commanded target is used in its place.
STALE_S = 0.2


class Calibration:
    def __init__(self, path):
        self.path = path
        self.load()

    def load(self):
        with open(self.path) as f:
            data = yaml.safe_load(f)
        self.joints = {j["servo"]: j for j in data["joints"]}
        self.rest = [float(v) for v in data["rest_deg"]]
        self.imu_pose = [float(v) for v in data.get("imu_deg", IMU_POSE_DEFAULT)]

    def save(self):
        joints = [{k: self.joints[s][k] for k in ("name", "servo", "zero_deg", "direction", "scale", "min_deg", "max_deg")}
                  for s in SERVOS]
        lines = [CALIBRATION_HEADER, "joints:\n"]
        for j in joints:
            lines.append("  - {" + ", ".join(f"{k}: {v}" for k, v in j.items()) + "}\n")
        lines.append("# Yahboom's folded rest pose, servo 1 to 6\n")
        lines.append(f"rest_deg: {self.rest}\n")
        lines.append("# IMU test pose: folded like the rest pose, with the wrist pitch levelling the gripper link\n")
        lines.append("# so it points away from the electronics board. Gripper closed.\n")
        lines.append(f"imu_deg: {self.imu_pose}\n")
        with open(self.path, "w") as f:
            f.writelines(lines)

    def to_rad(self, servo, deg):
        j = self.joints[servo]
        return j["direction"] * j["scale"] * math.radians(deg - j["zero_deg"])

    def to_deg(self, servo, rad):
        j = self.joints[servo]
        return j["zero_deg"] + math.degrees(rad) / (j["direction"] * j["scale"])

    def clamp(self, servo, deg):
        j = self.joints[servo]
        return min(max(deg, j["min_deg"]), j["max_deg"])

    def servo_of(self, name):
        return next((s for s, j in self.joints.items() if j["name"] == name), None)


class MoveRejected(ValueError):
    pass


def joint_limits(urdf_path):
    """{joint: (lower, upper)} in rad for every revolute joint in the URDF."""
    out = {}
    for j in ET.parse(urdf_path).getroot().findall("joint"):
        lim = j.find("limit")
        if j.get("type") == "revolute" and lim is not None:
            out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    return out


def mimic_joints(urdf_path):
    """[(joint, source joint, multiplier, offset)] for every mimic joint in the URDF."""
    out = []
    for j in ET.parse(urdf_path).getroot().findall("joint"):
        m = j.find("mimic")
        if m is not None:
            out.append((j.get("name"), m.get("joint"), float(m.get("multiplier", 1)), float(m.get("offset", 0))))
    return out


class ArmDriver(Node):
    def __init__(self):
        super().__init__("arm_driver")
        share = get_package_share_directory("fyp_arm")
        monitor_share = get_package_share_directory("fyp_monitor")
        self.calib = Calibration(self.declare_parameter(
            "calibration_file", os.path.join(share, "config", "arm_calibration.yaml")).value)
        urdf = self.declare_parameter("urdf_file", os.path.join(monitor_share, "urdf", "dofbot_light.urdf")).value
        self.rate = self.declare_parameter("rate_hz", 30.0).value
        self.safety = Safety(
            self.declare_parameter("safety_file", os.path.join(share, "config", "safety.yaml")).value,
            urdf, os.path.join(monitor_share, "meshes", "base_link.stl"))
        self.speed = self.safety.max_speed
        self.min_move_ms = self.declare_parameter("min_move_ms", 80).value
        port = self.declare_parameter("http_port", 8081).value
        self.console_dir = os.path.join(share, "console")
        self.model_dir = monitor_share
        self.mimics = mimic_joints(urdf)
        self.limits = joint_limits(urdf)

        self.lock = threading.Lock()
        self.measured = {}  # servo -> deg, last good reading
        self.measured_at = {}  # servo -> time.monotonic() of that reading
        self.read_ok = {s: 0 for s in SERVOS}
        self.read_fail = {s: 0 for s in SERVOS}
        self.target = {}  # servo -> deg, last commanded
        self.pending = None  # (targets, ms) waiting for the worker
        self.motion = {}  # servo -> (start deg, target deg, start time, end time) of the move in progress
        self.lagging_since = {}  # servo -> time it first fell more than stall_deg behind
        self.alert = ""  # last rejected move or stall, shown in the Arm Console
        self.torque = None  # unknown until set through this node
        self.last_error = ""
        self.unsaved = False
        try:
            self.bus = DofbotBus()
        except OSError as e:
            self.bus = None
            self.last_error = f"I2C bus unavailable: {e}"
            self.get_logger().error(self.last_error)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.servo_pub = self.create_publisher(JointState, "/arm/servo_angles", 10)
        self.status_pub = self.create_publisher(DiagnosticArray, "/arm/status", 10)
        self.create_subscription(JointState, "/arm/joint_command", self.on_joint_command, 10)
        self.create_subscription(JointState, "/arm/servo_command", self.on_servo_command, 10)
        self.teleop = {"mode": "off", "message": "Teleop node not running"}
        self.teleop_seen = 0.0
        self.teleop_pub = self.create_publisher(String, "/teleop/mode", 10)
        self.limits_pub = self.create_publisher(String, "/teleop/limits", 10)
        self.create_subscription(String, "/teleop/status", self.on_teleop_status, 10)
        self.workspace = None
        self.create_subscription(String, "/teleop/workspace", self.on_workspace,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.body = {"calibrated": False, "message": "Body node not running"}
        self.body_seen = 0.0
        self.body_pub = self.create_publisher(String, "/body/command", 10)
        self.gyrocal_sent = {}  # board: time the last gyro recalibration was asked for
        self.create_subscription(String, "/body/state", self.on_body_state, 10)
        self.create_timer(1.0, self.publish_limits)
        self.create_service(SetBool, "/arm/set_torque", self.srv_torque)
        self.create_service(Trigger, "/arm/home", lambda req, res: self.srv_trigger(res, self.home))
        self.create_service(Trigger, "/arm/rest", lambda req, res: self.srv_trigger(res, self.rest))
        self.create_service(Trigger, "/arm/hold", lambda req, res: self.srv_trigger(res, self.hold))
        self.create_timer(1.0, self.report_status)

        self.running = True
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()
        self.http = ThreadingHTTPServer(("0.0.0.0", port), make_handler(self))
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.get_logger().info(f"Arm Console on port {port}, reading the arm at {self.rate:.0f} Hz")

    # Commands -------------------------------------------------------------------------------

    def current(self):
        """Best known angle of each servo: the last reading if it is fresh, otherwise the last commanded
        target. While commands stream in, reads of the moving servo can fail for a while, and acting on an
        old reading would pull the arm back to where it was. Call with the lock held."""
        now = time.monotonic()
        return {s: deg if now - self.measured_at.get(s, 0.0) < STALE_S or s not in self.target else self.target[s]
                for s, deg in self.measured.items()}

    def joint_angles(self, servo_deg):
        return {self.calib.joints[s]["name"]: self.calib.to_rad(s, d) for s, d in servo_deg.items() if s in ARM_SERVOS}

    def plan(self, targets, ms=None, named=False, speed=None, interactive=False):
        """Checks a move to targets {servo: deg} and returns (targets, ms, message), or raises MoveRejected.

        speed (deg/s) slows the move below the cap. interactive moves come from a person at the Arm
        Console, who can see the arm and press Hold, so they skip the jump guard but keep every other check.
        """
        targets = {int(s): self.calib.clamp(int(s), float(d)) for s, d in targets.items() if int(s) in SERVOS}
        if not targets:
            raise MoveRejected("No servo targets given.")
        with self.lock:
            here = self.current()
            if self.pending:
                targets = {**self.pending[0], **targets}
        if len(here) < 6:
            raise MoveRejected("The arm's position isn't known yet, so it can't be moved.")
        if not named and not interactive:
            for s, d in targets.items():
                if abs(d - here[s]) > self.safety.max_step:
                    raise MoveRejected(f"Blocked: {ROLES[s].lower()} would jump {abs(d - here[s]):.0f} degrees in one "
                                       f"command (the limit is {self.safety.max_step:.0f}). Move it in smaller steps.")
        start = self.joint_angles(here)
        end = {**start, **self.joint_angles(targets)}
        ok, message, _ = self.safety.check_path(start, end)
        if not ok:
            raise MoveRejected(message)
        cap = self.speed / 2 if named else self.speed
        speed = min(float(speed), cap) if speed else cap
        delta = max(abs(d - here[s]) for s, d in targets.items())
        ms = max(int(ms or 0), self.min_move_ms, int(1000 * delta / speed))
        return targets, ms, message

    def move(self, targets, ms=None, named=False, speed=None, interactive=False):
        """Queues a checked move. Raises MoveRejected with the reason if it isn't safe."""
        try:
            targets, ms, message = self.plan(targets, ms, named, speed, interactive)
        except MoveRejected as e:
            self.alert = str(e)
            raise
        with self.lock:
            self.pending = (targets, ms)
        return {"targets": targets, "ms": ms, "check": message}

    def set_teleop(self, mode):
        msg = String()
        msg.data = mode
        self.teleop_pub.publish(msg)

    def on_teleop_status(self, msg):
        self.teleop = json.loads(msg.data)
        self.teleop_seen = time.monotonic()

    def on_workspace(self, msg):
        self.workspace = json.loads(msg.data)

    def on_body_state(self, msg):
        self.body = json.loads(msg.data)
        self.body_seen = time.monotonic()

    def body_command(self, command):
        msg = String()
        msg.data = command
        self.body_pub.publish(msg)

    def gyrocal(self, segment):
        """Asks a board to measure its gyro offset again. It must lie still for GYROCAL_S."""
        board = BOARDS[segment]
        os.makedirs(SHARED_DATA, exist_ok=True)
        with open(os.path.join(SHARED_DATA, f"imu_cmd_{board}"), "a") as f:
            f.write("gyrocal\n")
        self.gyrocal_sent[board] = time.time()
        return f"Recalibrating the gyro of IMU {board}: keep it lying still for {GYROCAL_S:.0f} s"

    def gyrocal_state(self):
        """Per board: recalibrating (asked for in the last GYROCAL_S plus a margin, no result yet), or the
        result of the last recalibration if it came in the last two minutes."""
        out, now = {}, time.time()
        for segment, board in BOARDS.items():
            try:
                with open(os.path.join(SHARED_DATA, f"imu_gyrocal_{board}.json")) as f:
                    result = json.load(f)
            except (OSError, ValueError):
                result = None
            sent = self.gyrocal_sent.get(board, 0.0)
            if result and result["t"] < sent:
                result = None  # from before the latest request
            if result and now - result["t"] < 120:
                out[segment] = result
            elif now - sent < GYROCAL_S + 8:
                out[segment] = {"running": True, "left_s": max(0, round(sent + GYROCAL_S + 1 - now))}
        return out

    def publish_limits(self):
        msg = String()
        msg.data = json.dumps({str(s): [self.calib.joints[s]["min_deg"], self.calib.joints[s]["max_deg"]]
                               for s in ARM_SERVOS})
        self.limits_pub.publish(msg)

    def home(self):
        self.move({s: self.calib.joints[s]["zero_deg"] for s in ARM_SERVOS}, named=True)
        return "Moving to the zero pose"

    def rest(self):
        self.move(dict(zip(SERVOS, self.calib.rest)), named=True)
        return "Moving to the rest pose"

    def imu(self):
        self.move(dict(zip(SERVOS, self.calib.imu_pose)), named=True)
        return "Moving to the IMU test pose"

    def hold_targets(self, here):
        """Targets that keep the arm where it is. A servo resting just outside its range is brought back
        in at the capped speed rather than snapping."""
        inside = {s: in_range(s, d) for s, d in here.items()}
        ms = max(200, int(1000 * max([abs(inside[s] - here[s]) for s in here] + [0]) / self.speed))
        return inside, ms

    def hold(self):
        with self.lock:
            here = self.current()
            self.pending = self.hold_targets(here) if len(here) == 6 else None
            self.alert = ""
        return "Holding the current position"

    def set_torque(self, on):
        if self.bus is None:
            raise RuntimeError(self.last_error)
        if on:
            # Without this, the servos would snap back to their last target after being moved by hand.
            with self.lock:
                here = dict(self.measured)
                self.pending = None
            if len(here) == 6:
                # A servo resting just outside its range is brought back in at the capped speed.
                inside, ms = self.hold_targets(here)
                self.bus.write(inside, max(ms, 300))
                with self.lock:
                    self.target.update(inside)
                    self.start_motion(here, inside, ms)
        self.bus.set_torque(on)
        self.torque = on
        return "Torque on" if on else "Torque off, the arm can be moved by hand"

    def on_joint_command(self, msg):
        targets = {}
        for name, rad in zip(msg.name, msg.position):
            servo = self.calib.servo_of(name)
            if servo:
                targets[servo] = self.calib.to_deg(servo, rad)
        self.move_from_topic(targets)

    def on_servo_command(self, msg):
        self.move_from_topic({int(n.replace("servo", "")): d for n, d in zip(msg.name, msg.position)
                              if n.startswith("servo")})

    def move_from_topic(self, targets):
        try:
            self.move(targets)
        except MoveRejected as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            if self.teleop.get("mode") == "on":
                # Teleop stops rather than pushing again: the operator decides what to do next.
                self.set_teleop("off")
                self.alert = f"Teleop stopped: {e}"

    def srv_torque(self, req, res):
        try:
            res.message, res.success = self.set_torque(req.data), True
        except Exception as e:
            res.message, res.success = str(e), False
        return res

    def srv_trigger(self, res, action):
        try:
            res.message, res.success = action(), True
        except MoveRejected as e:
            res.message, res.success = str(e), False
        return res

    # Bus loop -------------------------------------------------------------------------------

    def loop(self):
        period = 1.0 / self.rate
        while self.running:
            start = time.monotonic()
            if self.bus is not None:
                with self.lock:
                    pending, self.pending = self.pending, None
                if pending and 1 < len(pending[0]) < 6:
                    # Separate commands sent back to back can be dropped by the controller, so a move
                    # of several servos goes out as one command for all six. Servos not in the move
                    # are sent their current target, so they stay where they are.
                    with self.lock:
                        rest = {s: self.target.get(s, self.measured.get(s)) for s in SERVOS if s not in pending[0]}
                    if None not in rest.values():
                        pending = ({**rest, **pending[0]}, pending[1])
                if pending:
                    try:
                        self.bus.write(*pending)
                        with self.lock:
                            self.target.update(pending[0])
                            self.start_motion(self.current(), pending[0], pending[1])
                    except OSError as e:
                        self.last_error = f"write failed: {e}"
                # The first read of a servo just written can come back empty, so written servos are read
                # last, and once more after a short wait if that read is empty too.
                written = set(pending[0]) if pending else set()
                for servo in [s for s in SERVOS if s not in written] + [s for s in SERVOS if s in written]:
                    deg = self.bus.read(servo)
                    if deg is None and servo in written:
                        time.sleep(0.005)
                        deg = self.bus.read(servo)
                    with self.lock:
                        if deg is None:
                            self.read_fail[servo] += 1
                        else:
                            self.read_ok[servo] += 1
                            self.measured[servo] = deg
                            self.measured_at[servo] = time.monotonic()
                self.check_stall()
            self.publish()
            time.sleep(max(0.0, period - (time.monotonic() - start)))

    def start_motion(self, here, targets, ms):
        """Records where each servo should be over the next ms, for the stall check. Call with the lock held."""
        now = time.monotonic()
        for s, d in targets.items():
            if s in here:
                self.motion[s] = (here[s], in_range(s, d), now, now + ms / 1000.0)
        self.lagging_since = {}

    def check_stall(self):
        """Stops the whole arm if a joint stays more than stall_deg behind where it should be."""
        if self.torque is False:
            return
        now = time.monotonic()
        with self.lock:
            for s, (a, b, t0, t1) in list(self.motion.items()):
                if s == 6:
                    continue  # the gripper is meant to stop short when it closes on an object
                if now - self.measured_at.get(s, 0.0) >= STALE_S:
                    continue  # no fresh reading to judge by
                expected = b if now >= t1 else a + (b - a) * (now - t0) / (t1 - t0)
                lag = abs(self.measured.get(s, expected) - expected)
                if lag <= self.safety.stall_deg:
                    self.lagging_since.pop(s, None)
                    if now > t1 + 1.0:
                        del self.motion[s]
                    continue
                since = self.lagging_since.setdefault(s, now)
                if now - since < self.safety.stall_s:
                    continue
                here = self.current()
                self.alert = (f"Stopped: {ROLES[s].lower()} is stuck at {here[s]:.0f} degrees, {lag:.0f} behind where "
                              f"it should be. Holding the arm where it is. Check for an obstacle.")
                self.get_logger().error(self.alert)
                self.set_teleop("off")
                self.motion, self.lagging_since = {}, {}
                self.pending = None
                break
            else:
                return
        inside, ms = self.hold_targets(here)
        self.bus.write(inside, ms)
        with self.lock:
            self.target.update(inside)

    def joint_positions(self, override=None):
        """Model joint angles for the measured servo angles, with override {servo: deg} replacing some."""
        with self.lock:
            measured = dict(self.measured)
        servo_deg = {**measured, **(override or {})}
        pos = {self.calib.joints[s]["name"]: self.calib.to_rad(s, servo_deg.get(s, self.calib.joints[s]["zero_deg"]))
               for s in SERVOS}
        # Shown within the model's limits, so a gripper squeezing past closed doesn't overlap its fingers.
        for name, (lo, hi) in self.limits.items():
            if name in pos:
                pos[name] = min(max(pos[name], lo), hi)
        for name, source, mult, offset in self.mimics:
            pos[name] = mult * pos.get(source, 0.0) + offset
        return pos, measured

    def publish(self):
        pos, measured = self.joint_positions()
        stamp = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = stamp
        js.name, js.position = list(pos), list(pos.values())
        self.joint_pub.publish(js)
        sv = JointState()
        sv.header.stamp = stamp
        # Always servo 1 to 6 in order: a servo whose first read failed must not end up last.
        order = sorted(measured)
        sv.name = [f"servo{s}" for s in order]
        sv.position = [measured[s] for s in order]
        self.servo_pub.publish(sv)

    def report_status(self):
        with self.lock:
            ok, fail = dict(self.read_ok), dict(self.read_fail)
            for s in SERVOS:
                self.read_ok[s] = self.read_fail[s] = 0
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        entry = DiagnosticStatus(name="DOFBOT arm", hardware_id="dofbot")
        if self.bus is None:
            entry.level, entry.message = DiagnosticStatus.ERROR, self.last_error
        elif min(ok.values()) == 0:
            entry.level, entry.message = DiagnosticStatus.WARN, "a servo is not answering"
        else:
            entry.level, entry.message = DiagnosticStatus.OK, "reading"
        entry.values = [KeyValue(key="torque", value=str(self.torque))]
        entry.values += [KeyValue(key=f"servo{s}_reads_per_s", value=f"{ok[s]} ok, {fail[s]} failed") for s in SERVOS]
        array.status.append(entry)
        self.status_pub.publish(array)

    def state(self):
        pos, measured = self.joint_positions()
        with self.lock:
            target = dict(self.target)
        teleop = self.teleop if time.monotonic() - self.teleop_seen < 2.0 else \
            {"mode": "off", "message": "Teleop node not running"}
        body = self.body if time.monotonic() - self.body_seen < 2.0 else \
            {"calibrated": False, "message": "Body node not running"}
        ghost = None
        if teleop.get("mode") in ("preview", "on") and teleop.get("targets"):
            # The pose teleop is asking for, drawn as a ghost arm over the real one.
            ghost = self.joint_positions({int(k): v for k, v in teleop["targets"].items()})[0]
        safety = {"max_speed_dps": self.speed, "max_step_deg": self.safety.max_step,
                  "margin_mm": round(self.safety.margin * 1000), "alert": self.alert}
        if len(measured) == 6:
            gap, part, near = self.safety.clearance(self.joint_angles(measured))
            safety.update(clearance_mm=round(gap * 1000), part=part, near=near)
        return {
            "connected": self.bus is not None, "error": self.last_error, "torque": self.torque,
            "unsaved": self.unsaved, "speed_dps": self.speed, "safety": safety,
            "servos": [{"servo": s, "role": ROLES[s], **self.calib.joints[s],
                        "deg": measured.get(s), "target": target.get(s)} for s in SERVOS],
            "joints": pos, "rest_deg": self.calib.rest, "imu_deg": self.calib.imu_pose,
            "teleop": teleop, "teleop_joints": ghost, "body": body, "gyrocal": self.gyrocal_state(),
        }

    def destroy_node(self):
        self.running = False
        self.http.shutdown()
        super().destroy_node()


def make_handler(node):
    static_types = {".html": "text/html", ".js": "text/javascript", ".urdf": "application/xml",
                    ".stl": "model/stl", ".css": "text/css"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store" if ctype == "application/json" else "max-age=3600")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/state":
                return self.send(200, node.state())
            if path == "/api/workspace":
                return self.send(200, node.workspace or {})
            root, rel = (node.model_dir, path[len("/model/"):]) if path.startswith("/model/") \
                else (node.console_dir, path.lstrip("/") or "index.html")
            full = os.path.realpath(os.path.join(root, rel))
            if not full.startswith(os.path.realpath(root) + os.sep) or not os.path.isfile(full):
                return self.send(404, {"error": "not found"})
            with open(full, "rb") as f:
                self.send(200, f.read(), static_types.get(os.path.splitext(full)[1].lower(), "application/octet-stream"))

        def do_POST(self):
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length) or b"{}")
                self.send(200, {"ok": True, "message": self.dispatch(self.path, body)})
            except Exception as e:
                self.send(400, {"ok": False, "message": str(e)})

        def dispatch(self, path, body):
            c = node.calib
            if path in ("/api/servo", "/api/check"):
                targets = {int(k): v for k, v in body["servos"].items()}
                args = (body.get("ms"), False, body.get("speed_dps"), bool(body.get("interactive")))
                if path == "/api/check" or body.get("dry_run"):
                    targets, ms, message = node.plan(targets, *args)
                    return {"targets": targets, "ms": ms, "check": message, "dry_run": True}
                return node.move(targets, *args)
            if path == "/api/torque":
                if not body["on"] and not body.get("force"):
                    raise ValueError("Torque off is disabled for now: turning it back on has twice left the servos "
                                     "unresponsive until a power cycle.")
                return node.set_torque(bool(body["on"]))
            if path in ("/api/home", "/api/rest", "/api/imu", "/api/hold"):
                node.set_teleop("off")
                return getattr(node, path.split("/")[-1])()
            if path == "/api/teleop":
                mode = body["mode"]
                if mode not in ("off", "preview", "on"):
                    raise ValueError(f"unknown teleop mode {mode}")
                if mode == "on" and not node.teleop.get("allow_live"):
                    raise ValueError("Live teleop is switched off for now, only Preview is available")
                if mode == "on" and not node.torque:
                    raise ValueError("Turn torque on first")
                mapping = body.get("mapping")
                was_live = (node.teleop or {}).get("mode") == "on"
                node.set_teleop(f"{mode}:{mapping}" if mode != "off" and mapping in ("task", "joint") else mode)
                if mode == "off" and was_live:
                    # Only live teleop moved the arm. Ending a preview sends nothing to the servos,
                    # because a hold command switches them on.
                    node.hold()
                    return "Teleop off, holding"
                return {"off": "Teleop off", "preview": "Teleop preview requested",
                        "on": "Teleop on requested"}[mode]
            if path == "/api/body":
                command = body["command"]
                if command not in ("calibrate", "cancel"):
                    raise ValueError(f"unknown body command {command}")
                if command == "calibrate" and (node.teleop or {}).get("mode") in ("preview", "on"):
                    # The calibration poses would otherwise drive the arm.
                    was_live = node.teleop.get("mode") == "on"
                    node.set_teleop("off")
                    if was_live:
                        node.hold()
                node.body_command(command)
                return "Calibration requested" if command == "calibrate" else "Calibration cancelled"
            if path == "/api/gyrocal":
                if body.get("board") not in BOARDS:
                    raise ValueError(f"unknown board {body.get('board')}")
                return node.gyrocal(body["board"])
            if path == "/api/calibration":
                j = c.joints[int(body["servo"])]
                for key in ("zero_deg", "direction", "scale", "min_deg", "max_deg"):
                    if key in body:
                        j[key] = int(body[key]) if key == "direction" else round(float(body[key]), 2)
                node.unsaved = True
                return f"Servo {body['servo']} updated (not saved yet)"
            if path == "/api/calibration/zero_here":
                with node.lock:
                    here = dict(node.measured)
                for s in body.get("servos", list(range(1, 6))):
                    c.joints[int(s)]["zero_deg"] = round(here[int(s)], 1)
                node.unsaved = True
                return "Zero set to the current position (not saved yet)"
            if path == "/api/calibration/save":
                c.save()
                node.unsaved = False
                return f"Saved to {c.path}"
            if path == "/api/calibration/reload":
                c.load()
                node.unsaved = False
                return "Reloaded the saved calibration"
            raise ValueError(f"unknown request {path}")

    return Handler


def main():
    rclpy.init()
    node = ArmDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
