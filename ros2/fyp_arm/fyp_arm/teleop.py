"""Teleop prototype: the upper arm board drives the DOFBOT's base and shoulder.

The direction of the upper arm (the board's arm_axis, turned into the world frame by the board's
orientation) gives two angles: its heading in the horizontal plane and its elevation above the
horizontal. When teleop starts, both arms' current angles become the reference, and from then on
  base     = base at start     + base_sign     * base_gain     * (heading change)
  shoulder = shoulder at start + shoulder_sign * shoulder_gain * (elevation change)
so you can start from any comfortable pose. Stopping and starting again works like a clutch.

Modes, set on /teleop/mode (std_msgs/String):
  off      nothing is computed or sent
  preview  targets are computed and reported on /teleop/status, but the arm is not moved
  on       targets are sent to the arm driver on /arm/servo_command, where every command still
           goes through its safety checks (speed cap, jump guard, keep-out, stall stop)

Teleop stops itself (mode off) if the board's data stops for stale_s, and holds the base while the
upper arm points nearly straight up or down, where its heading is not defined.

Status, on /teleop/status (std_msgs/String, JSON) twenty times a second, including imu_age_ms: how old the
board's latest sample was when the targets were worked out, measured from when the Pi received it.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

BASE, SHOULDER = 1, 2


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
        self.imu_topic = p("imu_topic", "/imu/upper_arm").value
        # The board axis that runs along the upper arm, from shoulder to elbow (USB port toward the elbow).
        self.arm_axis = list(p("arm_axis", [1.0, 0.0, 0.0]).value)
        self.rate = p("rate_hz", 20.0).value
        self.base_gain = p("base_gain", 1.0).value
        self.shoulder_gain = p("shoulder_gain", 1.0).value
        self.base_sign = p("base_sign", 1.0).value
        self.shoulder_sign = p("shoulder_sign", 1.0).value
        self.smooth_s = p("smooth_s", 0.15).value  # time constant of the smoothing filter
        self.deadband = p("deadband_deg", 0.5).value  # changes smaller than this are not sent
        self.max_speed = p("max_speed_dps", 45.0).value
        self.base_range = p("base_range_deg", 75.0).value  # largest base change from the start
        self.limit_margin = p("limit_margin_deg", 5.0).value
        self.vertical_deg = p("vertical_deg", 75.0).value  # above this elevation the heading is unreliable
        self.stale_s = p("stale_s", 0.3).value

        self.mode = "off"
        self.message = "Off"
        self.q = None
        self.q_time = 0.0
        self.q_stamp = 0.0  # receive time stamped by the IMU bridge, on the Pi's clock
        self.servos = {}
        self.limits = {BASE: (0.0, 180.0), SHOULDER: (0.0, 180.0)}
        self.ref = None  # (heading, elevation, base, shoulder) at the start
        self.filtered = None  # smoothed targets {servo: deg}
        self.sent = None
        self.heading = self.elevation = None

        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, "/arm/servo_angles", self.on_servos, 10)
        self.create_subscription(String, "/teleop/mode", self.on_mode, 10)
        self.create_subscription(String, "/teleop/limits", self.on_limits, 10)
        self.cmd_pub = self.create_publisher(JointState, "/arm/servo_command", 10)
        self.status_pub = self.create_publisher(String, "/teleop/status", 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(0.05, self.publish_status)

    def on_imu(self, msg):
        o = msg.orientation
        self.q = (o.w, o.x, o.y, o.z)
        self.q_time = time.monotonic()
        self.q_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_servos(self, msg):
        self.servos = {int(n.replace("servo", "")): d for n, d in zip(msg.name, msg.position) if n.startswith("servo")}

    def on_limits(self, msg):
        # {"1": [min, max], "2": [min, max]} from the arm driver's calibration
        for k, v in json.loads(msg.data).items():
            self.limits[int(k)] = (float(v[0]), float(v[1]))

    def on_mode(self, msg):
        mode = msg.data.strip()
        if mode not in ("off", "preview", "on"):
            self.get_logger().warn(f"unknown teleop mode {mode}")
            return
        if mode == "off":
            self.stop("Off")
            return
        if not self.fresh():
            self.stop("No data from the upper arm board, so teleop did not start")
            return
        if BASE not in self.servos or SHOULDER not in self.servos:
            self.stop("The arm's position is not known yet, so teleop did not start")
            return
        heading, elevation = self.direction()
        if abs(elevation) > self.vertical_deg:
            self.stop("Raise your arm toward the robot first: it points too close to straight up or down to start")
            return
        b0, s0 = self.servos[BASE], self.servos[SHOULDER]
        inside = (b0, s0) == (self.clamp(BASE, b0), self.clamp(SHOULDER, s0))
        if mode == "on" and not inside:
            self.stop("The base or shoulder is outside the teleop range, so teleop did not start. "
                      "Move the arm to a pose first")
            return
        if mode == "preview":
            # The shoulder servo angle equals the upper link's elevation toward the robot's front,
            # so the ghost starts with its upper link pointing where the operator's arm points.
            # Starting from the real arm instead fails when it leans back past upright: raising the
            # arm then tips the ghost further back, which looks like pointing down.
            b0, s0 = self.clamp(BASE, b0), self.clamp(SHOULDER, self.shoulder_sign * elevation)
        # Starting fresh each time makes start a clutch: the current poses become the reference.
        self.ref = (heading, elevation, b0, s0)
        self.filtered = {BASE: b0, SHOULDER: s0}
        self.sent = dict(self.filtered)
        self.mode = mode
        self.message = "Preview: the arm does not move" if mode == "preview" else "Teleop on"
        self.get_logger().info(f"teleop {mode}, reference heading {heading:.1f} elevation {elevation:.1f}")

    def stop(self, message):
        self.mode = "off"
        self.message = message
        self.ref = None
        self.get_logger().info(message)

    def fresh(self):
        return self.q is not None and time.monotonic() - self.q_time < self.stale_s

    def direction(self):
        """(heading, elevation) of the upper arm in degrees. Heading grows counterclockwise seen from above."""
        v = qrot(self.q, self.arm_axis)
        n = math.sqrt(sum(c * c for c in v)) or 1.0
        x, y, z = (c / n for c in v)
        return math.degrees(math.atan2(y, x)), math.degrees(math.asin(max(-1.0, min(1.0, z))))

    def clamp(self, servo, deg):
        lo, hi = self.limits[servo]
        return max(lo + self.limit_margin, min(hi - self.limit_margin, deg))

    def tick(self):
        if self.q is not None:
            self.heading, self.elevation = self.direction()
        if self.mode == "off":
            return
        if not self.fresh():
            self.stop("Teleop stopped: no data from the upper arm board")
            return
        h0, e0, b0, s0 = self.ref
        raw = dict(self.filtered)
        if abs(self.elevation) <= self.vertical_deg:
            dh = max(-self.base_range, min(self.base_range, wrap(self.heading - h0)))
            raw[BASE] = self.clamp(BASE, b0 + self.base_sign * self.base_gain * dh)
        raw[SHOULDER] = self.clamp(SHOULDER, s0 + self.shoulder_sign * self.shoulder_gain * (self.elevation - e0))
        dt = 1.0 / self.rate
        alpha = dt / (self.smooth_s + dt)
        step = self.max_speed * dt
        for s in raw:
            change = alpha * (raw[s] - self.filtered[s])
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
        age = (time.time() - self.q_stamp) * 1000 if self.q_stamp else None
        status = {"mode": self.mode, "message": self.message, "board_ok": self.fresh(),
                  "heading": self.heading, "elevation": self.elevation,
                  "imu_age_ms": round(age) if age is not None else None}
        if self.ref is not None:
            status.update(heading_change=wrap(self.heading - self.ref[0]),
                          elevation_change=self.elevation - self.ref[1],
                          targets={str(s): round(d, 1) for s, d in self.filtered.items()})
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
