"""Drives the DOFBOT and publishes its measured joint angles, so the model in the dashboard follows the
real arm. This node must be the only program using the arm (stop Yahboom's YahboomArm.pyc first).

Topics:
  /joint_states        sensor_msgs/JointState, measured, every URDF joint (gripper links included)
  /arm/servo_angles    sensor_msgs/JointState, measured servo angles in degrees (servo1 to servo6)
  /arm/status          diagnostic_msgs/DiagnosticArray at 1 Hz
  /arm/joint_command   sensor_msgs/JointState in, target URDF joint angles in rad (any subset)
  /arm/servo_command   sensor_msgs/JointState in, target servo angles in degrees (servo1 to servo6)
Services:
  /arm/set_torque (std_srvs/SetBool), /arm/home, /arm/rest, /arm/hold (std_srvs/Trigger)
The Arm Console web page and its JSON API are served on http_port (default 8081).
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
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

from fyp_arm.dofbot_bus import DofbotBus

SERVOS = range(1, 7)
ROLES = {1: "Base rotation", 2: "Shoulder", 3: "Elbow", 4: "Wrist pitch", 5: "Wrist roll", 6: "Gripper"}
CALIBRATION_HEADER = """\
# How each servo angle (Arm_Lib degrees) maps to its URDF joint angle:
#   joint_rad = direction * scale * (servo_deg - zero_deg) * pi / 180
# zero_deg is the servo angle at which the joint matches the URDF zero pose (arm straight up).
# min_deg and max_deg are the commanded limits. The Arm Console edits and saves this file.
"""


class Calibration:
    def __init__(self, path):
        self.path = path
        self.load()

    def load(self):
        with open(self.path) as f:
            data = yaml.safe_load(f)
        self.joints = {j["servo"]: j for j in data["joints"]}
        self.rest = [float(v) for v in data["rest_deg"]]

    def save(self):
        joints = [{k: self.joints[s][k] for k in ("name", "servo", "zero_deg", "direction", "scale", "min_deg", "max_deg")}
                  for s in SERVOS]
        lines = [CALIBRATION_HEADER, "joints:\n"]
        for j in joints:
            lines.append("  - {" + ", ".join(f"{k}: {v}" for k, v in j.items()) + "}\n")
        lines.append("# Yahboom's folded rest pose, servo 1 to 6\n")
        lines.append(f"rest_deg: {self.rest}\n")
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
        self.speed = self.declare_parameter("speed_dps", 90.0).value
        self.min_move_ms = self.declare_parameter("min_move_ms", 80).value
        port = self.declare_parameter("http_port", 8081).value
        self.console_dir = os.path.join(share, "console")
        self.model_dir = monitor_share
        self.mimics = mimic_joints(urdf)

        self.lock = threading.Lock()
        self.measured = {}  # servo -> deg, last good reading
        self.read_ok = {s: 0 for s in SERVOS}
        self.read_fail = {s: 0 for s in SERVOS}
        self.target = {}  # servo -> deg, last commanded
        self.pending = None  # (targets, ms) waiting for the worker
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

    def move(self, targets, ms=None, speed=None):
        """Queues a move to targets {servo: deg}, clamped to the calibration limits."""
        targets = {int(s): self.calib.clamp(int(s), float(d)) for s, d in targets.items() if int(s) in SERVOS}
        if not targets:
            return {}
        with self.lock:
            if ms is None:
                start = {s: self.measured.get(s, self.target.get(s, d)) for s, d in targets.items()}
                delta = max(abs(targets[s] - start[s]) for s in targets)
                ms = max(self.min_move_ms, 1000 * delta / (speed or self.speed))
            merged = dict(self.pending[0]) if self.pending else {}
            merged.update(targets)
            self.pending = (merged, int(ms))
        return targets

    def home(self):
        self.move({s: self.calib.joints[s]["zero_deg"] for s in range(1, 6)}, speed=self.speed / 2)
        return "Moving to the zero pose"

    def rest(self):
        self.move(dict(zip(SERVOS, self.calib.rest)), speed=self.speed / 2)
        return "Moving to the rest pose"

    def hold(self):
        with self.lock:
            here = dict(self.measured)
        self.move(here, ms=200)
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
                self.bus.write(here, 300)
                with self.lock:
                    self.target.update(here)
        self.bus.set_torque(on)
        self.torque = on
        return "Torque on" if on else "Torque off, the arm can be moved by hand"

    def on_joint_command(self, msg):
        targets = {}
        for name, rad in zip(msg.name, msg.position):
            servo = self.calib.servo_of(name)
            if servo:
                targets[servo] = self.calib.to_deg(servo, rad)
        self.move(targets)

    def on_servo_command(self, msg):
        self.move({int(n.replace("servo", "")): d for n, d in zip(msg.name, msg.position) if n.startswith("servo")})

    def srv_torque(self, req, res):
        try:
            res.message, res.success = self.set_torque(req.data), True
        except Exception as e:
            res.message, res.success = str(e), False
        return res

    def srv_trigger(self, res, action):
        res.message, res.success = action(), True
        return res

    # Bus loop -------------------------------------------------------------------------------

    def loop(self):
        period = 1.0 / self.rate
        while self.running:
            start = time.monotonic()
            if self.bus is not None:
                with self.lock:
                    pending, self.pending = self.pending, None
                if pending:
                    try:
                        self.bus.write(*pending)
                        with self.lock:
                            self.target.update(pending[0])
                    except OSError as e:
                        self.last_error = f"write failed: {e}"
                for servo in SERVOS:
                    deg = self.bus.read(servo)
                    with self.lock:
                        if deg is None:
                            self.read_fail[servo] += 1
                        else:
                            self.read_ok[servo] += 1
                            self.measured[servo] = deg
            self.publish()
            time.sleep(max(0.0, period - (time.monotonic() - start)))

    def joint_positions(self):
        with self.lock:
            measured = dict(self.measured)
        pos = {self.calib.joints[s]["name"]: self.calib.to_rad(s, measured.get(s, self.calib.joints[s]["zero_deg"]))
               for s in SERVOS}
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
        sv.name = [f"servo{s}" for s in measured]
        sv.position = list(measured.values())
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
        return {
            "connected": self.bus is not None, "error": self.last_error, "torque": self.torque,
            "unsaved": self.unsaved, "speed_dps": self.speed,
            "servos": [{"servo": s, "role": ROLES[s], **self.calib.joints[s],
                        "deg": measured.get(s), "target": target.get(s)} for s in SERVOS],
            "joints": pos, "rest_deg": self.calib.rest,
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
            if path == "/api/servo":
                return node.move({int(k): v for k, v in body["servos"].items()}, body.get("ms"))
            if path == "/api/torque":
                return node.set_torque(bool(body["on"]))
            if path in ("/api/home", "/api/rest", "/api/hold"):
                return getattr(node, path.split("/")[-1])()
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
