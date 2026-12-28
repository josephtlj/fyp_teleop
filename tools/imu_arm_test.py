#!/usr/bin/env python3
"""IMU accuracy test on the DOFBOT: moves one joint at a time through known angles while
tools/imu_arm_record.py records the board and the servo angles.

Runs on the Pi host and drives the arm through the Arm Console API, so every move goes through the
driver's safety checks. The gripper is never commanded.

  python3 tools/imu_arm_test.py --plan            print every target without moving the arm
  python3 tools/imu_arm_test.py --out DIR         run the test, writing the step log to DIR/events.csv

Each joint starts from the IMU test pose and does:
  static: steps of 15 degrees out to +30 and -30, holding 3 s at each
  sweep:  0 to +30 to -30 to 0, twice, at 15, 30 and 45 degrees per second
With --smooth, moves are streamed as small steps STREAM_HZ times a second, so the joint turns at a
steady speed instead of starting and stopping every 15 degrees.
Each joint stays at least LIMIT_MARGIN degrees inside its limits, so a joint near the end of its
range (like the elbow at 0 in the folded pose) is only tested in the direction it can move.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request

API = "http://localhost:8081"
JOINTS = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist_pitch", 5: "wrist_roll"}
STATIC_OFFSETS = [15, 30, 15, 0, -15, -30, -15, 0]
STATIC_SPEED = 20
HOLD_S = 3.0
SWEEP_SPEEDS = [15, 30, 45]
SWEEP_PATH = [15, 30, 15, 0, -15, -30, -15, 0]
SWEEP_CYCLES = 2
REACH = 30
STREAM_HZ = 20
LIMIT_MARGIN = 5


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(API + path, data=data, method="GET" if body is None else "POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        # The driver answers a refused move with status 400 and {"ok": false, "message": ...}.
        return json.loads(e.read() or b"{}")


def reach(zero, limits):
    """How far the joint can go below and above zero, at most REACH and LIMIT_MARGIN inside its limits."""
    lo = max(-REACH, limits[0] + LIMIT_MARGIN - zero)
    hi = min(REACH, limits[1] - LIMIT_MARGIN - zero)
    return min(lo, 0), max(hi, 0)


def offsets(path, lo, hi):
    """path with each offset limited to lo..hi, dropping repeats that would not move the joint."""
    out = []
    for off in path:
        off = max(lo, min(hi, off))
        if not out or off != out[-1]:
            out.append(off)
    return out


def build_plan(pose, limits, static_only=False, speeds=SWEEP_SPEEDS, cycles=SWEEP_CYCLES, sweeps_only=False):
    """[(servo, phase, offset, target, speed)] in order."""
    scale = REACH / 30
    steps = []
    for servo, name in JOINTS.items():
        zero = pose[servo - 1]
        lo, hi = reach(zero, limits[servo])
        if not sweeps_only:
            for off in offsets([o * scale for o in STATIC_OFFSETS], lo, hi):
                steps.append((servo, "static", off, zero + off, STATIC_SPEED))
        if static_only:
            continue
        for speed in speeds:
            for _ in range(cycles):
                for off in offsets([o * scale for o in SWEEP_PATH], lo, hi):
                    steps.append((servo, f"sweep{speed}", off, zero + off, speed))
    return steps


class Aborted(Exception):
    pass


def measured(servo):
    s = call("/api/state")
    if s["safety"]["alert"]:
        raise Aborted(s["safety"]["alert"])
    return s["servos"][servo - 1]["deg"]


def move(servo, target, speed=None):
    body = {"servos": {str(servo): target}}
    if speed is not None:
        body["speed_dps"] = speed
    r = call("/api/servo", body)
    if not r.get("ok", True) or "error" in r:
        raise Aborted(r.get("message", r))


def stream(servo, start, target, speed):
    """Moves servo from start to target at speed, as small steps sent STREAM_HZ times a second.
    The spacing of the steps sets the speed. Giving each step a speed as well would make the driver
    time it from the last measured angle, which trails the arm, so the joint would fall behind."""
    steps = max(1, math.ceil(abs(target - start) / speed * STREAM_HZ))
    due = time.time()
    for i in range(1, steps + 1):
        move(servo, start + (target - start) * i / steps)
        due += 1 / STREAM_HZ
        time.sleep(max(0.0, due - time.time()))


def wait_arrival(servo, target, timeout):
    """True once the joint is within 3 degrees of its target, or has stopped moving within 6 degrees.
    A joint carrying the arm's weight, like the shoulder leaning forward, settles a little short."""
    end = time.time() + timeout
    last, still_since = None, None
    while time.time() < end:
        now = measured(servo)
        if abs(now - target) < 3:
            return True
        if last is not None and abs(now - last) < 0.3:
            still_since = still_since or time.time()
            if time.time() - still_since > 0.5 and abs(now - target) < 6:
                return True
        else:
            still_since = None
        last = now
        time.sleep(0.1)
    return False


def main():
    global REACH
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", action="store_true", help="print the targets and exit without moving")
    ap.add_argument("--out", help="folder for events.csv")
    ap.add_argument("--joints", default="1,2,3,4,5", help="servos to test, for example 3,4")
    ap.add_argument("--smooth", action="store_true", help="stream moves as small steps")
    ap.add_argument("--reach", type=float, default=REACH,
                    help="largest offset in degrees, the other offsets are scaled to match")
    ap.add_argument("--static-only", action="store_true", help="skip the sweeps")
    ap.add_argument("--sweeps-only", action="store_true", help="skip the static holds")
    ap.add_argument("--speeds", default=",".join(str(v) for v in SWEEP_SPEEDS), help="sweep speeds in deg/s")
    ap.add_argument("--cycles", type=int, default=SWEEP_CYCLES, help="sweeps at each speed")
    args = ap.parse_args()
    REACH = args.reach

    state = call("/api/state")
    pose = state["imu_deg"]
    only = {int(j) for j in args.joints.split(",")}
    limits = {s["servo"]: (s["min_deg"], s["max_deg"]) for s in state["servos"]}
    speeds = [float(v) for v in args.speeds.split(",")]
    plan = [s for s in build_plan(pose, limits, args.static_only, speeds, args.cycles, args.sweeps_only)
            if s[0] in only]
    if args.plan:
        print(json.dumps({"imu_pose": pose, "steps": plan}))
        return
    here = [s["deg"] for s in state["servos"]]
    if any(abs(here[i] - pose[i]) > 3 for i in range(5)):
        sys.exit(f"The arm is not in the IMU pose (now {here}). Press IMU pose in the Arm Console first.")

    os.makedirs(args.out, exist_ok=True)
    log = open(os.path.join(args.out, "events.csv"), "w", newline="")
    w = csv.writer(log)
    w.writerow(["t", "servo", "joint", "phase", "event", "offset_deg", "target_deg", "speed_dps"])

    def event(servo, phase, ev, off, target, speed):
        w.writerow([f"{time.time():.3f}", servo, JOINTS[servo], phase, ev, off, f"{target:.1f}", speed])
        log.flush()

    try:
        last_phase, last_servo, commanded = None, None, None
        for servo, phase, off, target, speed in plan:
            if phase != last_phase and last_phase is not None:
                time.sleep(1.0)
            if servo != last_servo:
                commanded = pose[servo - 1]
            last_phase, last_servo = phase, servo
            event(servo, phase, "start", off, target, speed)
            current = measured(servo)
            if args.smooth:
                stream(servo, commanded, target, speed)
            else:
                move(servo, target, speed)
            commanded = target
            event(servo, phase, "command", off, target, speed)
            if phase != "static" and not args.smooth:
                time.sleep(abs(target - current) / speed)
            if phase == "static":
                wait = 3 if args.smooth else abs(target - current) / speed + 3
                if not wait_arrival(servo, target, wait):
                    raise Aborted(f"{JOINTS[servo]} did not reach {target:.1f}")
                time.sleep(0.5)
                event(servo, phase, "hold_start", off, target, speed)
                time.sleep(HOLD_S)
                event(servo, phase, "hold_end", off, target, speed)
        print("Test finished")
    except (Aborted, KeyboardInterrupt) as e:
        call("/api/hold", {})
        print(f"Stopped and holding: {e}")
        sys.exit(1)
    finally:
        log.close()


if __name__ == "__main__":
    main()
