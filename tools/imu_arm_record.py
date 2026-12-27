#!/usr/bin/env python3
"""Records one IMU board and the measured servo angles to CSV for the IMU accuracy test.

Runs inside the ROS2 container:
  python3 imu_arm_record.py OUT_DIR [imu topic, default /imu/upper_arm]
Writes OUT_DIR/imu.csv (t, qw, qx, qy, qz) and OUT_DIR/servos.csv (t, servo1 to servo6 in degrees).
Times are the receive time on the Pi, the same clock tools/imu_arm_test.py logs its steps with.
"""
import csv
import os
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


def main():
    out = sys.argv[1]
    topic = sys.argv[2] if len(sys.argv) > 2 else "/imu/upper_arm"
    os.makedirs(out, exist_ok=True)
    imu_f = open(os.path.join(out, "imu.csv"), "w", newline="")
    servo_f = open(os.path.join(out, "servos.csv"), "w", newline="")
    imu_w, servo_w = csv.writer(imu_f), csv.writer(servo_f)
    imu_w.writerow(["t", "qw", "qx", "qy", "qz"])
    servo_w.writerow(["t"] + [f"servo{i}" for i in range(1, 7)])

    def on_imu(m):
        q = m.orientation
        imu_w.writerow([f"{time.time():.3f}", q.w, q.x, q.y, q.z])

    def on_servos(m):
        # Match angles to servos by name, not by position in the message.
        deg = dict(zip(m.name, m.position))
        servo_w.writerow([f"{time.time():.3f}"] + [f"{deg[f'servo{i}']:.2f}" if f"servo{i}" in deg else ""
                                                    for i in range(1, 7)])

    rclpy.init()
    node = rclpy.create_node("imu_arm_record")
    node.create_subscription(Imu, topic, on_imu, qos_profile_sensor_data)
    node.create_subscription(JointState, "/arm/servo_angles", on_servos, 50)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        imu_f.close()
        servo_f.close()


if __name__ == "__main__":
    main()
