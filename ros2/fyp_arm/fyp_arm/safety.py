"""Safety checks for every arm move: where the arm would be, and whether it stays clear of the table,
the base and any keep-out boxes. Plain Python with no ROS imports, so it can be tested on any computer.

Positions are in metres in the URDF base_link frame: x points from the base towards the gripper side
(the electronics board is on the -x side), y to the left, z up. The table is the plane under the base.
"""
import math
import struct
import xml.etree.ElementTree as ET

import yaml

# Points on the arm that are checked, as segments between two link frames with a radius for the link's
# thickness. The shoulder link is left out: its servo range can't bring it near the base or the table.
SEGMENTS = [
    # name, from link, to link, radius (m)
    ("elbow", "arm3_Link", "arm3_Link", 0.020),
    ("forearm", "arm3_Link", "arm4_Link", 0.020),
    ("wrist", "arm4_Link", "arm5_Link", 0.020),
    ("camera", "Camera_Link", "Camera_Link", 0.022),
    ("gripper", "arm5_Link", "Gripping_point_Link", 0.030),
]
ARM_JOINTS = ["arm1_Joint", "arm2_Joint", "arm3_Joint", "arm4_Joint", "arm5_Joint"]
SAMPLE_SPACING = 0.01
CELL = 0.01


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
            [-sp, cp * sr, cp * cr, xyz[2]],
            [0, 0, 0, 1]]


def rotation(axis, angle):
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0],
            [0, 0, 0, 1]]


class Kinematics:
    """Forward kinematics for the arm links, read from the URDF."""

    def __init__(self, urdf_path):
        self.joints = {}  # child link -> (parent link, joint name, origin matrix, axis)
        for j in ET.parse(urdf_path).getroot().findall("joint"):
            o, a = j.find("origin"), j.find("axis")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            axis = [float(v) for v in a.get("xyz").split()] if a is not None and j.get("type") != "fixed" else None
            self.joints[j.find("child").get("link")] = (j.find("parent").get("link"), j.get("name"),
                                                        transform(xyz, rpy), axis)

    def frames(self, angles):
        """{link: 4x4 matrix in base_link} for every link, given {joint name: rad}."""
        out = {"base_link": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}

        def frame(link):
            if link not in out:
                parent, name, origin, axis = self.joints[link]
                m = mat_mul(frame(parent), origin)
                if axis is not None:
                    m = mat_mul(m, rotation(axis, angles.get(name, 0.0)))
                out[link] = m
            return out[link]

        for link in self.joints:
            frame(link)
        return out


class HeightMap:
    """Highest point of the base mesh in each 1 cm cell, read from a binary STL in base_link coordinates."""

    def __init__(self, stl_path):
        with open(stl_path, "rb") as f:
            data = f.read()
        count = struct.unpack("<I", data[80:84])[0]
        self.top = {}
        for i in range(count):
            base = 84 + i * 50 + 12
            for k in range(3):
                x, y, z = struct.unpack("<3f", data[base + 12 * k: base + 12 * k + 12])
                key = (round(x / CELL), round(y / CELL))
                if z > self.top.get(key, -1.0):
                    self.top[key] = z

    def highest(self, x, y, radius):
        """Highest base point under a sphere of this radius centred above (x, y), or None if clear."""
        reach = radius + CELL / 2
        n = int(math.ceil(reach / CELL))
        cx, cy = round(x / CELL), round(y / CELL)
        best = None
        for i in range(cx - n, cx + n + 1):
            for j in range(cy - n, cy + n + 1):
                z = self.top.get((i, j))
                if z is not None and math.hypot(i * CELL - x, j * CELL - y) <= reach and (best is None or z > best):
                    best = z
        return best


class Safety:
    def __init__(self, config_path, urdf_path, base_stl_path):
        with open(config_path) as f:
            cfg = yaml.safe_load(f)
        self.max_speed = float(cfg["max_speed_dps"])
        self.max_step = float(cfg["max_step_deg"])
        self.margin = float(cfg["margin_m"])
        self.table_z = float(cfg["table_z_m"])
        self.stall_deg = float(cfg["stall_deg"])
        self.stall_s = float(cfg["stall_s"])
        self.boxes = cfg.get("keep_out_boxes") or []
        self.kin = Kinematics(urdf_path)
        self.base = HeightMap(base_stl_path)

    def points(self, angles):
        """[(part name, (x, y, z), radius)] sampled along the checked parts of the arm."""
        f = self.kin.frames(angles)
        out = []
        for name, a, b, r in SEGMENTS:
            pa = [f[a][i][3] for i in range(3)]
            pb = [f[b][i][3] for i in range(3)]
            if name == "camera":
                # The camera body hangs below its frame origin along the link's -z.
                pa = [pa[i] - 0.015 * f[a][i][2] for i in range(3)]
                pb = pa
            n = max(1, int(math.dist(pa, pb) / SAMPLE_SPACING))
            for k in range(n + 1):
                t = k / n
                out.append((name, tuple(pa[i] + t * (pb[i] - pa[i]) for i in range(3)), r))
        return out

    def clearance(self, angles):
        """(smallest gap in metres, which part, what it would hit) for a pose. Negative means touching."""
        worst = (float("inf"), "", "")
        for part, (x, y, z), r in self.points(angles):
            gap = z - r - self.table_z
            if gap < worst[0]:
                worst = (gap, part, "the table")
            top = self.base.highest(x, y, r)
            if top is not None and z - r - top < worst[0]:
                worst = (z - r - top, part, "the base or the electronics board")
            for box in self.boxes:
                lo, hi = box["min"], box["max"]
                d = [max(lo[i] - p, 0.0, p - hi[i]) for i, p in enumerate((x, y, z))]
                gap = math.sqrt(sum(v * v for v in d)) - r
                if gap < worst[0]:
                    worst = (gap, part, box.get("name", "a keep-out box"))
        return worst

    def check_path(self, start, end, step_deg=2.0):
        """Checks a straight move in joint space from start to end ({joint name: rad}).

        Returns (ok, message, smallest gap). A move that starts inside the margin is allowed only if the
        gap never shrinks along the way, so the arm can be moved back out but never further in.
        """
        names = [n for n in ARM_JOINTS if n in start or n in end]
        span = max([abs(end.get(n, start.get(n, 0)) - start.get(n, end.get(n, 0))) for n in names] + [0.0])
        steps = max(1, int(math.degrees(span) / step_deg))
        previous = self.clearance(start)[0]
        escaping = previous < self.margin
        worst = (float("inf"), "", "")
        for k in range(1, steps + 1):
            t = k / steps
            pose = {n: start.get(n, 0) + t * (end.get(n, start.get(n, 0)) - start.get(n, 0)) for n in names}
            gap = self.clearance(pose)
            worst = min(worst, gap)
            if escaping and gap[0] >= self.margin:
                escaping = False
            blocked = gap[0] < previous - 0.001 if escaping else gap[0] < self.margin
            if blocked:
                where = "at the end of the move" if k == steps else f"{round(100 * t)}% of the way"
                reason = "closer than it already is" if escaping else f"under the {self.margin * 1000:.0f} mm limit"
                return False, (f"Blocked: the {gap[1]} would come within {gap[0] * 1000:.0f} mm of {gap[2]} "
                               f"{where}, {reason}."), worst[0]
            previous = gap[0] if escaping else previous
        return True, f"Clear: closest approach {worst[0] * 1000:.0f} mm ({worst[1]} to {worst[2]}).", worst[0]
