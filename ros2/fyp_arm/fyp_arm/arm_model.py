"""Arm models for task-space teleop: where the operator's hand is, and the DOFBOT's inverse kinematics.

Both work in the robot's base frame: x forward, y to the left, z up (m). The operator's body frame from
the body node uses the same axes, so a hand moved to the operator's left moves the gripper to the
robot's left.

The DOFBOT's base turns about z, and the shoulder, elbow and wrist pitch all bend in one vertical plane
through the base axis, so the inverse kinematics splits into the base angle (the target's direction
seen from above) and a planar problem in that plane. With five joints the gripper's position and its
pitch can be set but not its heading, so the pitch is chosen (gripper_pitch, 0 is level, -90 points
straight down) and only the position follows the operator. Joint angles are those of the URDF: all
zero with the arm straight up, positive shoulder, elbow and wrist pitch tilting the arm forward.
"""
import math

import yaml

# DOFBOT dimensions from dofbot.urdf (m). The small sideways offsets of the joints (under 3 mm) are left out.
SHOULDER_Z = 0.0925 + 0.033  # shoulder pitch axis above the base plate
L1 = 0.08285  # shoulder to elbow
L2 = 0.08285  # elbow to wrist pitch
L3 = 0.078149 + 0.068091  # wrist pitch to the gripping point between the fingers
JOINTS = ("arm1_Joint", "arm2_Joint", "arm3_Joint", "arm4_Joint")


def human_hand(upper, forearm, l_upper=0.30, l_hand=0.35):
    """The middle of the operator's palm relative to the shoulder, from the upper arm and forearm
    directions (unit vectors in the body frame) and typical lengths (m): shoulder to elbow, and elbow to
    the middle of the palm. The forearm board sits above the wrist and cannot see the wrist bend, so the
    hand is taken as straight on from the forearm, as it is when holding a joystick. The lengths only set
    how far the hand moves for a given change of angle, so they need not match the operator's arm."""
    return tuple(l_upper * u + l_hand * f for u, f in zip(upper, forearm))


def fk(q):
    """Gripping point (x, y, z) and gripper pitch (deg, 0 level) for joint angles {name: rad}."""
    q1, q2, q3, q4 = (q[n] for n in JOINTS)
    a1, a2, a3 = q2, q2 + q3, q2 + q3 + q4  # each link's tilt from straight up, toward the front
    r = L1 * math.sin(a1) + L2 * math.sin(a2) + L3 * math.sin(a3)
    z = SHOULDER_Z + L1 * math.cos(a1) + L2 * math.cos(a2) + L3 * math.cos(a3)
    return (r * math.cos(q1), r * math.sin(q1), z), 90.0 - math.degrees(a3)


def ik(target, pitch_deg, z_min=0.03, r_min=0.06, elbow_max_deg=85.0, yaw_hint=0.0):
    """Joint angles {name: rad} that put the gripping point at target (x, y, z) with the gripper at
    pitch_deg. A target out of reach is moved to the nearest point the arm can reach: kept above
    z_min, at least r_min out from the base axis, and with the wrist neither further from the
    shoulder than the arm's length nor so close that the elbow would bend past elbow_max_deg (the
    elbow servo turns 90 degrees each way from straight). Returns (joints, moved), where moved is
    True if the target had to be moved. The shoulder and wrist limits are checked by the caller."""
    x, y, z = target
    moved = False
    if z < z_min:
        z, moved = z_min, True
    r = math.hypot(x, y)
    yaw = math.atan2(y, x) if r > 1e-4 else yaw_hint
    if r < r_min:
        r, moved = r_min, True  # right above the base the base angle is undefined
    phi = math.radians(pitch_deg)
    rw = r - L3 * math.cos(phi)  # wrist pitch joint, in the arm's plane, relative to the shoulder
    zw = z - L3 * math.sin(phi) - SHOULDER_Z
    d = math.hypot(rw, zw)
    reach = L1 + L2 - 0.001
    near = math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * math.cos(math.radians(elbow_max_deg)))
    if d > reach or d < near:
        k = reach if d > reach else near
        if d < 1e-6:
            rw, zw, d = k, 0.0, 1.0  # wrist exactly on the shoulder: push it forward
        rw, zw, d, moved = rw * k / d, zw * k / d, k, True
    q3 = math.acos(max(-1.0, min(1.0, (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2))))
    # The elbow bends forward and stays above the line from the shoulder to the wrist.
    q2 = math.atan2(rw, zw) - math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
    q4 = (math.pi / 2 - phi) - q2 - q3
    return {"arm1_Joint": yaw, "arm2_Joint": q2, "arm3_Joint": q3, "arm4_Joint": q4}, moved


class ServoMap:
    """Joint angle to servo angle conversion and limits, from the arm driver's calibration file."""

    def __init__(self, path):
        with open(path) as f:
            data = yaml.safe_load(f)
        self.joints = {j["name"]: j for j in data["joints"]}
        self.rest = [float(v) for v in data["rest_deg"]]  # servo 1 to 6 in the folded rest pose

    def rest_joints(self):
        """Joint angles {name: rad} of the arm joints in the rest pose."""
        return {n: self.to_rad(n, self.rest[self.servo(n) - 1]) for n in JOINTS}

    def servo(self, name):
        return self.joints[name]["servo"]

    def to_deg(self, name, rad):
        j = self.joints[name]
        return j["zero_deg"] + math.degrees(rad) / (j["direction"] * j["scale"])

    def to_rad(self, name, deg):
        j = self.joints[name]
        return j["direction"] * j["scale"] * math.radians(deg - j["zero_deg"])

    def clamp(self, name, deg, margin=0.0):
        j = self.joints[name]
        return min(max(deg, j["min_deg"] + margin), j["max_deg"] - margin)
