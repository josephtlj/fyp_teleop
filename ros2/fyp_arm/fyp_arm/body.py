"""Body model: turns the three boards' orientations into arm directions relative to the torso.

Boards, with topics set in fyp_imu_bridge's config: the torso (board 1), the upper arm (board 2) and
the forearm just above the wrist (board 3). A two-pose calibration works out how each board sits on
the body, so the boards can be strapped on any way round and nobody needs to measure their arm:
  pose 1  stand straight, straight arm hanging down
  pose 2  straight arm forward at shoulder height, palm down
  pose 3  hand on the belly button as if holding a joystick there
Pose 1 gives, from gravity alone, which board axis runs along the upper arm and which points up on
the torso. Pose 2 gives the forward direction (where the upper arm points) and the torso board's
forward axis. In both poses the forearm is in line with the upper arm, so the two poses give which
forearm board axis runs along the forearm, and pose 2 gives zero twist (palm down). The calibration
also absorbs any constant heading difference between the boards' compasses. Pose 3 is measured with the
calibration from poses 1 and 2 and saved as the joystick pose: the upper arm and forearm directions and
the forearm twist there. Task-space teleop puts the gripper at its ready point when the hand is there.

The forearm board sits above the wrist rather than in the hand, so bending the wrist does not move
it (a board held in the hand let wrist bends show up as impossible elbow angles), while twisting the
forearm still turns it.

After calibration, directions are given in the body frame: x forward from the chest, y to the left,
z up, the same axes as the robot's base. The frame turns with the torso about the vertical only, so
turning round moves nothing, and leaning does not tilt it (up stays up).

Commands on /body/command (std_msgs/String): calibrate, cancel.
State on /body/state (std_msgs/String, JSON) fifty times a second, with a warning if the chest
board tilts far from how it was calibrated, which usually means it has moved on its strap, or if a
board seems to be drifting: turning steadily about the same axis for several seconds while the other
two are still. That is a gyro offset measured while the board was moving (each board measures it when
switched on), and the cure is a gyro recalibration with the board lying still.
The calibration is saved to calibration_file and loaded at start, so a restart keeps it. Redo it
whenever a board is strapped on again.
"""
import json
import math
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from fyp_arm.teleop import qrot, wrap

SEGMENTS = ("torso", "upper_arm", "forearm")
NAMES = {"torso": "torso", "upper_arm": "upper arm", "forearm": "forearm"}
UP = (0.0, 0.0, 1.0)
DOWN = (0.0, 0.0, -1.0)

STEPS = {
    "pose1": "Pose 1: stand straight, facing the same way as the robot's front. Let your arm hang "
             "straight down.",
    "hold1": "Pose 1: hold still",
    "pose2": "Pose 2: raise your straight arm forward to shoulder height, palm facing down. Keep your "
             "body still.",
    "hold2": "Pose 2: hold still",
    "pose3": "Pose 3: put your hand on your belly button as if holding a joystick there: upper arm "
             "relaxed at your side, elbow bent, wrist straight. Keep your body still.",
    "hold3": "Pose 3: hold still",
}


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    n = math.sqrt(dot(a, a))
    return tuple(x / n for x in a) if n > 1e-6 else None


def flatten(v, axis):
    """v with its part along the unit vector axis removed, normalised. None if v lies along axis."""
    k = dot(v, axis)
    return norm(tuple(x - k * a for x, a in zip(v, axis)))


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def into_board(q, v):
    """A world vector in the coordinates of the board whose orientation is q."""
    return qrot(conj(q), v)


def q_angle(a, b):
    """Angle in degrees between two orientations."""
    return math.degrees(2 * math.acos(min(1.0, abs(dot(a, b)))))


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def turned(qa, qb):
    """The rotation from orientation qa to qb as a vector in world coordinates, its length in degrees."""
    d = qmul(qb, conj(qa))
    if d[0] < 0:
        d = tuple(-v for v in d)
    angle = 2 * math.degrees(math.acos(min(1.0, d[0])))
    s = math.sqrt(max(1e-12, 1.0 - d[0] * d[0]))
    return tuple(v / s * angle for v in d[1:]) if angle > 1e-3 else (0.0, 0.0, 0.0)


def q_mean(qs):
    """Mean of orientations that are close together."""
    s = [0.0] * 4
    for q in qs:
        k = 1.0 if dot(q, qs[0]) >= 0 else -1.0
        for i in range(4):
            s[i] += k * q[i]
    return norm(s)


def yaw(v, deg):
    """v turned by deg about the vertical, counterclockwise seen from above."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def heading(v):
    return math.degrees(math.atan2(v[1], v[0]))


def elevation(v):
    return math.degrees(math.asin(max(-1.0, min(1.0, v[2]))))


def solve(p1, p2, max_off_deg=25.0, max_torso_deg=15.0):
    """Works out how each board sits on the body from the mean orientation of each board in the two
    poses. Returns (calibration, problems): problems is a list of reasons the poses were not held
    well enough, empty when the calibration can be used."""
    quality, problems = {}, []
    along = into_board(p1["upper_arm"], DOWN)  # pointing down in pose 1, away from the shoulder
    up2 = into_board(p2["upper_arm"], UP)
    # In pose 2 the upper arm should be level, at right angles to up. How far it was from level
    # also shows how far it was from straight down in pose 1.
    off = math.degrees(math.asin(min(1.0, abs(dot(along, up2)))))
    quality["upper_arm_off_deg"] = round(off, 1)
    if off > max_off_deg:
        return None, [f"The upper arm was {off:.0f} degrees away from straight down in pose 1 or from "
                      "level in pose 2"]
    arm_axis = flatten(along, up2)
    forward = heading(qrot(p2["upper_arm"], arm_axis))
    fwd = (math.cos(math.radians(forward)), math.sin(math.radians(forward)), 0.0)
    # The forearm points down in pose 1 and forward in pose 2. Each pose gives the board axis along
    # the forearm, the mean of the two is used, and the angle between them shows how well the arm
    # was kept straight.
    a1, a2 = into_board(p1["forearm"], DOWN), into_board(p2["forearm"], fwd)
    off = math.degrees(math.acos(max(-1.0, min(1.0, dot(a1, a2)))))
    quality["forearm_off_deg"] = round(off, 1)
    if off > max_off_deg:
        problems.append(f"The forearm board's direction differed by {off:.0f} degrees between the poses. "
                        "Keep your arm straight in both")
    moved = q_angle(p1["torso"], p2["torso"])
    quality["torso_moved_deg"] = round(moved, 1)
    if moved > max_torso_deg:
        problems.append(f"Your body moved {moved:.0f} degrees between the poses. Keep it still")
    if problems:
        return None, problems
    forearm_axis = norm(tuple(x + y for x, y in zip(a1, a2)))
    up = norm(tuple(a + b for a, b in zip(into_board(p1["torso"], UP), into_board(p2["torso"], UP))))
    return {"upper_arm_axis": arm_axis, "forearm_axis": forearm_axis,
            "forearm_up": flatten(into_board(p2["forearm"], UP), forearm_axis),  # zero twist, palm down
            "torso_up": up, "torso_forward": flatten(into_board(p2["torso"], fwd), up),
            "forward_heading": forward, "quality": quality, "layout": "forearm"}, []


def directions(cal, qt, qu, qf):
    """Upper arm and forearm directions in the body frame, and the forearm twist (deg, None when the
    forearm points nearly straight up or down), from one orientation of each board."""
    f = qrot(qt, cal["torso_forward"])
    turn = -heading(f)
    up_arm = yaw(qrot(qu, cal["upper_arm_axis"]), turn)
    h = qrot(qf, cal["forearm_axis"])
    roll = None
    ref = flatten(UP, h) if abs(h[2]) < 0.9 else None
    if ref is not None:
        face = flatten(qrot(qf, cal["forearm_up"]), h)
        roll = math.degrees(math.atan2(dot(cross(ref, face), h), dot(ref, face)))
    return up_arm, yaw(h, turn), roll


def joystick(cal, p3):
    """The joystick pose from pose 3, or (None, problem) if it does not look like one."""
    up_arm, forearm, roll = directions(cal, p3["torso"], p3["upper_arm"], p3["forearm"])
    bend = math.degrees(math.acos(max(-1.0, min(1.0, dot(up_arm, forearm)))))
    if not 40.0 <= bend <= 140.0 or abs(elevation(forearm)) > 45.0:
        return None, (f"Pose 3 did not look like a joystick pose (elbow bent {bend:.0f} degrees, forearm "
                      f"{elevation(forearm):.0f} degrees from level). Bend your elbow and keep your forearm "
                      "roughly level")
    return {"upper_arm": [round(v, 4) for v in up_arm], "forearm": [round(v, 4) for v in forearm],
            "roll": None if roll is None else round(roll, 1), "elbow": round(bend, 1)}, None


class Body(Node):
    def __init__(self):
        super().__init__("body")
        p = self.declare_parameter
        self.topics = {s: p(s + "_topic", f"/imu/{s}").value for s in SEGMENTS}
        self.cal_file = p("calibration_file", "/root/colcon_ws/fyp_data/body_calibration.json").value
        self.countdown_s = p("countdown_s", 10.0).value  # time to get into each pose
        self.hold_s = p("hold_s", 1.0).value  # how long each pose is averaged over
        self.still_deg = p("still_deg", 3.0).value  # largest wobble allowed while holding a pose
        self.timeout_s = p("capture_timeout_s", 6.0).value  # give up if a pose is not held still by then
        self.stale_s = p("stale_s", 0.3).value
        self.tilt_warn = p("tilt_warn_deg", 45.0).value  # chest board tilt that suggests it has moved
        self.drift_min = p("drift_min_dps", 2.5).value  # steady turning faster than this counts as drift
        self.drift = {}  # board: consecutive checks that looked like drift
        self.drift_rate = {}
        self.next_drift_check = 0.0

        self.samples = {s: deque(maxlen=250) for s in SEGMENTS}  # (receive time, quaternion)
        self.cal = self.load()
        self.step = "idle"
        self.step_until = 0.0
        self.hold_from = 0.0
        self.poses = []
        self.message = "Calibrated" if self.cal else "Not calibrated"
        self.last_yaw = None

        for s in SEGMENTS:
            self.create_subscription(Imu, self.topics[s], lambda m, s=s: self.on_imu(s, m), qos_profile_sensor_data)
        self.create_subscription(String, "/body/command", self.on_command, 10)
        self.state_pub = self.create_publisher(String, "/body/state", 10)
        self.create_timer(0.02, self.tick)

    def load(self):
        try:
            with open(self.cal_file) as f:
                cal = json.load(f)
            if cal.get("layout") != "forearm" or "joystick" not in cal:
                return None  # made when board 3 was held in the hand, or before the joystick pose
            self.get_logger().info(f"loaded body calibration from {self.cal_file}")
            return cal
        except (OSError, ValueError):
            return None

    def save(self):
        os.makedirs(os.path.dirname(self.cal_file), exist_ok=True)
        with open(self.cal_file, "w") as f:
            json.dump(self.cal, f, indent=1)

    def on_imu(self, seg, msg):
        o = msg.orientation
        self.samples[seg].append((time.monotonic(), (o.w, o.x, o.y, o.z)))

    def latest(self, seg):
        """The segment's latest orientation, or None if its board has gone quiet."""
        buf = self.samples[seg]
        if buf and time.monotonic() - buf[-1][0] < self.stale_s:
            return buf[-1][1]
        return None

    def on_command(self, msg):
        cmd = msg.data.strip()
        if cmd == "calibrate":
            missing = [s for s in SEGMENTS if self.latest(s) is None]
            if missing:
                names = [NAMES[s] for s in missing]
                listed = ", ".join(names[:-1]) + " and " + names[-1] if len(names) > 1 else names[0]
                self.message = f"Calibration not started: no data from the {listed} board" + \
                    ("s" if len(names) > 1 else "")
                return
            self.poses = []
            self.set_step("pose1", self.countdown_s)
        elif cmd == "cancel" and self.step != "idle":
            self.step = "idle"
            self.message = "Calibration cancelled" + (", the previous one is still in use" if self.cal else "")

    def set_step(self, step, seconds):
        self.step = step
        self.step_until = time.monotonic() + seconds
        self.message = STEPS[step]

    def check_drift(self, now, window=4):
        """Every half second: looks for a board turning steadily (each of the last window seconds by a
        similar amount about a similar axis, faster than drift_min) while the other boards are still."""
        if now < self.next_drift_check:
            return
        self.next_drift_check = now + 0.5
        steps = {}
        for s in SEGMENTS:
            buf = list(self.samples[s])
            if not buf or now - buf[-1][0] > self.stale_s or now - buf[0][0] < window:
                steps[s] = None
                continue
            marks = []
            for k in range(window, -1, -1):
                marks.append(min(buf, key=lambda x: abs(x[0] - (now - k)))[1])
            steps[s] = [turned(a, b) for a, b in zip(marks, marks[1:])]
        for s in SEGMENTS:
            v = steps[s]
            others = [steps[o] for o in SEGMENTS if o != s]
            steady = False
            if v is not None and all(o is not None for o in others):
                rates = [math.sqrt(dot(r, r)) for r in v]
                mean = tuple(sum(r[i] for r in v) / len(v) for i in range(3))
                size = math.sqrt(dot(mean, mean))
                aligned = size > 0 and all(dot(r, mean) / (math.sqrt(dot(r, r)) * size + 1e-9) > 0.85 for r in v)
                still = all(math.sqrt(dot(r, r)) < 1.5 for o in others for r in o)
                steady = min(rates) > self.drift_min and max(rates) < 1.6 * min(rates) and aligned and still
                if steady:
                    self.drift_rate[s] = sum(rates) / len(rates)
            self.drift[s] = self.drift.get(s, 0) + 1 if steady else 0

    def drifting(self):
        """(board, deg/s) of a board that has looked like it is drifting for two seconds, or None."""
        for s in SEGMENTS:
            if self.drift.get(s, 0) >= 4:
                return s, self.drift_rate[s]
        return None

    def held(self, now):
        """Mean orientation of every board over the last hold_s, or a reason it is not ready."""
        means = {}
        for s in SEGMENTS:
            qs = [q for t, q in self.samples[s] if now - t <= self.hold_s]
            if len(qs) < 10:
                return None, f"no data from the {NAMES[s]} board"
            m = q_mean(qs)
            wobble = max(q_angle(m, q) for q in qs)
            if wobble > self.still_deg:
                why = f"the {NAMES[s]} board is still moving, by {wobble:.0f} degrees"
                if self.drifting() and self.drifting()[0] == s:
                    why += ". If you are holding still, its gyro is drifting: see the warning about recalibrating it"
                return None, why
            means[s] = m
        return means, None

    def calibrate_step(self, now):
        if self.step in ("pose1", "pose2", "pose3") and now >= self.step_until:
            self.set_step("hold" + self.step[-1], self.timeout_s)
            self.hold_from = now
        elif self.step in ("hold1", "hold2", "hold3") and now - self.hold_from >= self.hold_s:
            means, why = self.held(now)
            if means is None:
                if now >= self.step_until:
                    self.message = f"Calibration failed in pose {self.step[-1]}: {why}" + \
                        (". The previous calibration is still in use" if self.cal else "")
                    self.step = "idle"
                else:
                    self.message = f"{STEPS[self.step]} ({why})"
                return
            self.poses.append(means)
            if self.step in ("hold1", "hold2"):
                self.set_step("pose" + str(int(self.step[-1]) + 1), self.countdown_s)
                return
            self.step = "idle"
            cal, problems = solve(*self.poses[:2])
            if not problems:
                cal["joystick"], problem = joystick(cal, self.poses[2])
                problems = [problem] if problem else []
            if problems:
                self.message = "Calibration failed: " + ". ".join(problems) + \
                    (". The previous calibration is still in use" if self.cal else "")
                return
            cal["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
            self.cal = cal
            self.last_yaw = None
            self.save()
            self.message = "Calibrated"
            self.get_logger().info(f"body calibrated: {cal['quality']}")

    def tick(self):
        now = time.monotonic()
        self.check_drift(now)
        if self.step != "idle":
            self.calibrate_step(now)
        state = {"calibrated": self.cal is not None, "message": self.message, "step": self.step,
                 "countdown": round(self.step_until - now, 1) if self.step in ("pose1", "pose2", "pose3") else None,
                 "boards": {s: self.latest(s) is not None for s in SEGMENTS}}
        if self.cal:
            state["quality"] = self.cal.get("quality")
            state["calibrated_at"] = self.cal.get("time")
            state["joystick"] = self.cal.get("joystick")
            state.update(self.measure())
        drift = self.drifting()
        if drift:
            board, rate = drift
            state["drift"] = {"board": board, "rate_dps": round(rate, 1)}
            state["warning"] = (f"The {NAMES[board]} board (IMU {SEGMENTS.index(board) + 1}) seems to be drifting: "
                                f"turning about {rate:.0f} degrees a second on its own while the other boards are "
                                "still. Lay it flat on the table, keep it still and press its Recalibrate gyro button")
        msg = String()
        msg.data = json.dumps(state)
        self.state_pub.publish(msg)

    def measure(self):
        """Directions of the torso, upper arm and forearm in the body frame, from the latest data."""
        c = self.cal
        out = {}
        qt = self.latest("torso")
        if qt is not None:
            f = qrot(qt, c["torso_forward"])
            if math.hypot(f[0], f[1]) > 0.3:  # the forward axis turns vertical only in a very deep bow
                self.last_yaw = heading(f)
        if self.last_yaw is None:
            return out
        turn = -self.last_yaw
        if qt is not None:
            up = yaw(qrot(qt, c["torso_up"]), turn)
            out["torso"] = {"turn": round(wrap(self.last_yaw - c["forward_heading"]), 1),
                            "up": [round(v, 4) for v in up],
                            "lean_forward": round(math.degrees(math.atan2(up[0], up[2])), 1),
                            "lean_left": round(math.degrees(math.atan2(up[1], up[2])), 1)}
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))
            if tilt > self.tilt_warn:
                out["warning"] = (f"The chest board is tilted {tilt:.0f} degrees from how it was calibrated. "
                                  "If you are standing straight, it has moved on its strap: calibrate again")
        dirs = {}
        for seg in ("upper_arm", "forearm"):
            q = self.latest(seg)
            if q is None:
                continue
            d = yaw(qrot(q, c[seg + "_axis"]), turn)
            dirs[seg] = d
            out[seg] = {"dir": [round(v, 4) for v in d], "azimuth": round(heading(d), 1),
                        "elevation": round(elevation(d), 1)}
        qh = self.latest("forearm")
        if qh is not None:
            h = qrot(qh, c["forearm_axis"])
            ref = flatten(UP, h) if abs(h[2]) < 0.9 else None  # twist is not defined pointing up or down
            if ref is not None:
                face = flatten(qrot(qh, c["forearm_up"]), h)
                # Zero with the palm down. Positive when the forearm turns clockwise as you look along
                # it, like a key turned right.
                out["forearm"]["roll"] = round(math.degrees(math.atan2(dot(cross(ref, face), h), dot(ref, face))), 1)
        if len(dirs) == 2:
            out["elbow"] = round(math.degrees(math.acos(max(-1.0, min(1.0, dot(*dirs.values()))))), 1)
        return out


def main():
    rclpy.init()
    node = Body()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
