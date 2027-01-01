# fyp_teleop

NTU Final Year Project CCDS26-0299: 6-DOF Robotic ARM based system #2.

An assistive reach system: a Yahboom DOFBOT 6-DOF arm teleoperated through three wearable IMU sensors (Adafruit Feather nRF52840 Sense) streaming over Bluetooth LE.

## Platform

- Raspberry Pi 5 running Yahboom's image `dofbot_pi5_20260702` (Debian 12 host)
- ROS2 Humble inside Yahboom's `dofbot_ai:3.0.2` container, `ROS_DOMAIN_ID=62`
- The container is reused across boots (see `~/Docker_ROS.sh` on the Pi)

Yahboom's own code (APP_DOFBOT, their example packages, Arm_Lib) is not part of this repository. Only their robot model is included.

## Layout

| Folder | Contents | Runs on |
|---|---|---|
| `firmware/` | Feather nRF52840 Sense firmware | IMU boards, built on the Mac |
| `host/` | Bluetooth LE IMU scripts (reader, recorder, calibration, bridge) | Pi host |
| `ros2/` | ROS2 packages (IMU bridge, arm driver, live monitor) | Pi, inside the container |
| `description/` | Yahboom's DOFBOT robot model, kept as a reference copy | |
| `tools/` | Start, setup and backup scripts, dashboard layout, model viewer | Pi or Mac |
| `docs/` | Notes and test results | |

### Structure

```
fyp_teleop/
├── firmware/
│   └── imu_stream/              IMU board firmware (Madgwick filter, 50 Hz stream)
├── host/                        Pi host scripts, run in ~/fyp_venv
│   ├── ble_common.py            shared Bluetooth helpers
│   ├── ble_imu_test.py          read one board
│   ├── multi_imu_record.py      record all 3 boards to CSV
│   ├── mag_calibrate.py         magnetometer calibration
│   ├── filter_compare.py        filter comparison study
│   └── imu_ble_bridge.py        forwards board data to ROS2 over UDP
├── ros2/                        ROS2 packages, built with colcon in the container
│   ├── fyp_imu_bridge/          publishes /imu/torso, /imu/upper_arm, /imu/forearm, /imu/status
│   ├── fyp_arm/                 arm driver and Arm Console (port 8081)
│   │   ├── fyp_arm/dofbot_bus.py      talks to the arm controller over I2C
│   │   ├── fyp_arm/arm_driver.py      ROS2 node, web API, calibration
│   │   ├── fyp_arm/safety.py          speed cap, jump guard, keep-out zones, stall stop
│   │   ├── fyp_arm/teleop.py          teleop: task space (gripper follows the wrist) or joint mode
│   │   ├── fyp_arm/arm_model.py       operator wrist position and DOFBOT inverse kinematics
│   │   ├── fyp_arm/body.py            body calibration: arm and remote directions relative to the torso
│   │   ├── console/index.html         Arm Console web page
│   │   ├── config/arm_calibration.yaml  servo zero, direction and limits per joint
│   │   └── config/safety.yaml         safety limits and keep-out boxes
│   └── fyp_monitor/             starts everything for the live dashboard
│       ├── launch/monitor.launch.py
│       ├── urdf/dofbot_light.urdf     robot model pointing at the light meshes
│       └── meshes/*.stl               simplified 3D shapes of each arm part (7 MB)
├── description/
│   └── dofbot_urdf/             Yahboom's original model package
│       ├── urdf/dofbot.urdf           the model their kinematics service uses
│       └── meshes/                    full detail shapes (84 MB, not in git)
├── tools/
│   ├── container_setup.sh       everything installed inside the container
│   ├── imu_bridge.sh            start or stop the IMU bridge
│   ├── monitor.sh               start or stop the arm driver and dashboard
│   ├── systemd/fyp-monitor.service  starts monitor.sh when the Pi boots
│   ├── dashboard/fyp_dashboard.json Lichtblick layout
│   ├── view_urdf.sh             opens the offline model viewer on the Mac
│   ├── urdf_viewer/index.html   the viewer page
│   └── backup_from_pi.sh        copies ~/fyp_data from the Pi to the Mac
└── docs/
    ├── imu_notes.md             firmware, calibration and test results
    ├── ros2_bridge.md           IMU bridge
    ├── arm.md                   arm driver, Arm Console, calibration, safety and body calibration
    ├── dashboard.md             live dashboard
    └── literature.md            papers behind the teleop design and the evaluation plan
```

## Notes

- Everything installed inside the container is recorded in `tools/container_setup.sh`, so the container can be rebuilt.
- The `host/` scripts run on the Pi host in the venv `~/fyp_venv` (needs `bleak`). IMU firmware, calibration and test results are in `docs/imu_notes.md`.
- The IMU data reaches ROS2 through `host/imu_ble_bridge.py` and the `fyp_imu_bridge` package. Start and stop both with `tools/imu_bridge.sh`. Details in `docs/ros2_bridge.md`.
- The arm driver (`fyp_arm`) owns the arm and serves the Arm Console at http://yahboom.local:8081 for control, live 3D sync and calibration. Every move is checked against the safety limits in `ros2/fyp_arm/config/safety.yaml` (speed cap, jump guard, keep-out zones for the table and base, stall stop). Details in `docs/arm.md`.
- A live dashboard starts on the Pi at boot. Open http://yahboom.local:8080/?ds=foxglove-websocket&ds.url=ws://yahboom.local:8765 in Chrome. Details in `docs/dashboard.md`. `tools/view_urdf.sh` opens an offline, labelled model of the arm.
- The robot model is Yahboom's. The simplified meshes in `ros2/fyp_monitor/meshes` are made from their originals so the dashboard loads quickly.
- Recordings and other large data live in `~/fyp_data` on the Pi, outside git. Back them up from the Mac with `tools/backup_from_pi.sh`.
- Files created inside the container are owned by root. If git or an editor can't modify them, run `sudo chown -R pi:pi ~/colcon_ws/src/fyp_teleop` on the Pi.
