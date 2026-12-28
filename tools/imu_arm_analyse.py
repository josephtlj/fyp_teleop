#!/usr/bin/env python3
"""Compares the IMU with the servo angles for one run of tools/imu_arm_test.py.

  python3 tools/imu_arm_analyse.py RUN_DIR [RUN_DIR ...]

For each joint it finds the axis the board turned around (from the hold furthest from the start), then
measures how far the board turned about that axis against how far the servo turned:
  static: the error at each 3 s hold, relative to the hold at the start angle
  sweep:  the error while moving at each speed, and the lag that best lines the two up
  drift:  how far the board's reading at the start angle moved between the first and last hold there
  tilt only: for joints that tilt the board, the same comparison using only the direction of gravity
          inside the board, which heading drift (a wrong gyro offset with the compass off) cannot affect
"""
import bisect
import csv
import math
import os
import sys


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qmean(qs):
    ref = qs[0]
    acc = [0.0] * 4
    for q in qs:
        s = 1 if sum(a * b for a, b in zip(q, ref)) >= 0 else -1
        acc = [a + s * b for a, b in zip(acc, q)]
    n = math.sqrt(sum(a * a for a in acc))
    return tuple(a / n for a in acc)


def relative(ref, q):
    """Rotation from ref to q, in the board's frame, as a unit quaternion with w >= 0."""
    r = qmul(qconj(ref), q)
    return r if r[0] >= 0 else tuple(-a for a in r)


def angle_about(r, axis):
    """Signed rotation angle (degrees) of r about axis."""
    return math.degrees(2 * math.atan2(sum(a * b for a, b in zip(r[1:], axis)), r[0]))


def total_angle(r):
    return math.degrees(2 * math.acos(min(1.0, abs(r[0]))))


def tilt_and_heading(ref, q):
    """How far the board tilted relative to gravity, and how far its heading (the board's x axis
    projected on the horizontal) turned, from ref to q, in degrees. Tilt is corrected by gravity,
    heading only by the magnetometer, so the two show where an error comes from."""
    def down(q):
        return qmul(qmul(qconj(q), (0, 0, 0, 1)), q)[1:]

    def heading(q):
        v = qmul(qmul(q, (0, 1, 0, 0)), qconj(q))[1:]
        return math.degrees(math.atan2(v[1], v[0]))
    a, b = down(ref), down(q)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))))
    return tilt, (heading(q) - heading(ref) + 180) % 360 - 180


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def down_in_board(q):
    return qmul(qmul(qconj(q), (0, 0, 0, 1)), q)[1:]


def tilt_about(dref, d, axis):
    """Signed angle (degrees) gravity turned from dref to d inside the board, about axis."""
    return math.degrees(math.atan2(sum(a * b for a, b in zip(cross(dref, d), axis)), sum(a * b for a, b in zip(dref, d))))


def load(run):
    def rows(name):
        with open(os.path.join(run, name)) as f:
            return list(csv.DictReader(f))
    imu = [(float(r["t"]), (float(r["qw"]), float(r["qx"]), float(r["qy"]), float(r["qz"]))) for r in rows("imu.csv")]
    servos = [(float(r["t"]), [float(r[f"servo{i}"]) for i in range(1, 7)]) for r in rows("servos.csv")
              if all(r[f"servo{i}"] for i in range(1, 7))]
    return imu, servos, rows("events.csv")


def window(samples, t0, t1):
    i = bisect.bisect_left([s[0] for s in samples], t0)
    out = []
    while i < len(samples) and samples[i][0] <= t1:
        out.append(samples[i][1])
        i += 1
    return out


def interp_servo(servos, times, servo):
    ts = [s[0] for s in servos]
    out = []
    for t in times:
        i = bisect.bisect_left(ts, t)
        if i <= 0 or i >= len(ts):
            out.append(None)
            continue
        (ta, a), (tb, b) = servos[i - 1], servos[i]
        out.append(a[servo - 1] + (b[servo - 1] - a[servo - 1]) * (t - ta) / (tb - ta))
    return out


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else float("nan")


def analyse_joint(name, servo, imu, servos, events):
    holds = []
    start = None
    for e in events:
        if e["phase"] != "static":
            continue
        if e["event"] == "hold_start":
            start = float(e["t"])
        elif e["event"] == "hold_end":
            end = float(e["t"])
            q = qmean(window(imu, start, end))
            s = sum(v[servo - 1] for v in window(servos, start, end)) / max(1, len(window(servos, start, end)))
            holds.append((int(float(e["offset_deg"])), q, s, start))
    zero_holds = [h for h in holds if h[0] == 0]
    ref = zero_holds[0]
    plus = max(holds, key=lambda h: abs(h[0]))
    rp = relative(ref[1], plus[1])
    n = math.sqrt(sum(a * a for a in rp[1:]))
    axis = tuple(a / n for a in rp[1:])
    sign = 1 if (plus[2] - ref[2]) * angle_about(rp, axis) >= 0 else -1

    print(f"\n{name} (servo {servo})")
    print("  static holds        servo turned   board turned   error   off-axis   tilt   heading")
    static_err = []
    for off, q, s, _ in holds:
        r = relative(ref[1], q)
        board = sign * angle_about(r, axis)
        servo_d = s - ref[2]
        off_axis = math.sqrt(max(0.0, total_angle(r) ** 2 - angle_about(r, axis) ** 2))
        err = board - servo_d
        if q is not ref[1]:
            static_err.append(err)
        tilt, head = tilt_and_heading(ref[1], q)
        print(f"    offset {off:+4d}       {servo_d:+7.2f}        {board:+7.2f}      {err:+6.2f}   {off_axis:5.2f}"
              f"    {tilt:5.2f}  {head:+6.2f}")
    drift = total_angle(relative(zero_holds[0][1], zero_holds[-1][1])) if len(zero_holds) > 1 else float("nan")
    print(f"  static: RMS error {rms(static_err):.2f} deg, worst {max(abs(e) for e in static_err):.2f} deg")
    if len(zero_holds) > 1:
        print(f"  return to start angle: board differs by {drift:.2f} deg over "
              f"{zero_holds[-1][3] - zero_holds[0][3]:.0f} s")
    else:
        print("  return to start angle: not measured (the joint only moves one way from the start)")

    results = {"static_rms": rms(static_err), "static_max": max(abs(e) for e in static_err), "drift": drift}

    # Tilt only, for joints that tilt the board: gravity's direction inside the board, about the axis it
    # turned around between the start hold and the furthest hold.
    tilt_axis = None
    d_ref, d_far = down_in_board(ref[1]), down_in_board(plus[1])
    c = cross(d_ref, d_far)
    n = math.sqrt(sum(a * a for a in c))
    if n > math.sin(math.radians(5)):
        tilt_axis = tuple(a / n for a in c)
        tsign = 1 if plus[2] - ref[2] >= 0 else -1
        tilt_err = [tsign * tilt_about(d_ref, down_in_board(q), tilt_axis) - (s - ref[2])
                    for _, q, s, _ in holds if q is not ref[1]]
        print(f"  tilt only: static RMS error {rms(tilt_err):.2f} deg")
    phases = sorted({e["phase"] for e in events if e["phase"].startswith("sweep")}, key=lambda p: float(p[5:]))
    for phase in phases:
        ts = [float(e["t"]) for e in events if e["phase"] == phase]
        t0, t1 = ts[0], ts[-1] + 0.6
        samples = [(t, q) for t, q in imu if t0 <= t <= t1]
        board = [sign * angle_about(relative(ref[1], q), axis) for _, q in samples]
        best = None
        for lag_ms in range(0, 301, 10):
            sv = interp_servo(servos, [t - lag_ms / 1000 for t, _ in samples], servo)
            errs = [b - (v - ref[2]) for b, v in zip(board, sv) if v is not None]
            e = rms(errs)
            if best is None or e < best[1]:
                best = (lag_ms, e)
            if lag_ms == 0:
                no_lag = e
        line = (f"  {phase[5:]:>3} deg/s sweep: RMS error {no_lag:.2f} deg as recorded, "
                f"{best[1]:.2f} deg after shifting by the best lag of {best[0]} ms")
        if tilt_axis:
            sv = interp_servo(servos, [t for t, _ in samples], servo)
            terr = [tsign * tilt_about(d_ref, down_in_board(q), tilt_axis) - (v - ref[2])
                    for (_, q), v in zip(samples, sv) if v is not None]
            line += f", tilt only {rms(terr):.2f} deg"
        print(line)
        results[phase] = (no_lag, best[1], best[0])
    return results


def main():
    for run in sys.argv[1:]:
        imu, servos, events = load(run)
        print(f"Run {os.path.basename(run.rstrip('/'))}: {len(imu)} IMU samples, {len(servos)} servo readings")
        joints = sorted({(int(e["servo"]), e["joint"]) for e in events})
        for servo, name in joints:
            analyse_joint(name, servo, imu, servos, [e for e in events if int(e["servo"]) == servo])


if __name__ == "__main__":
    main()
