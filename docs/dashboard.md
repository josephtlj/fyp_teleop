# Live dashboard

Everything runs on the Pi. The dashboard is a web page served by the Pi, so any computer on the
same network only needs a browser (Chrome works best). Closing the page does not stop the robot.

```
Pi 5                                                              Mac or PC
  dofbot container                                                   Chrome
    fyp_imu_bridge          /imu/*, /tf  ─┐
    robot_state_publisher   /tf          ─┼─ foxglove_bridge :8765 ─┐
    arm_driver              /joint_states ┘   Arm Console :8081 ────┤
                                                                    ├── WiFi ── bookmark
  lichtblick container (web dashboard, preloaded layout) :8080 ─────┘
```

## Open it

Bookmark this in Chrome:

http://yahboom.local:8080/?ds=foxglove-websocket&ds.url=ws://yahboom.local:8765

It connects and loads the layout `tools/dashboard/fyp_dashboard.json` by itself. If the name
does not resolve, replace `yahboom.local` with the Pi's address (`hostname -I` on the Pi) in
both places.

## Starting and stopping

The systemd service `fyp-monitor` starts the dashboard at boot, after Yahboom's login script has
started the dofbot container. By hand, on the Pi:

```
tools/monitor.sh start|stop|status   # bridge, model and Lichtblick
tools/imu_bridge.sh start            # adds the IMU boards (needs the boards on)
```

The service file is `tools/systemd/fyp-monitor.service`. Install or reinstall it with:

```
sudo cp tools/systemd/fyp-monitor.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable fyp-monitor
```

## What the layout shows

| Panel | Shows |
|---|---|
| 3D | The DOFBOT model, plus the 3 IMU boards as axes 30 cm beside it (upper arm on top, hand at the bottom) |
| Diagnostics | Each board's status, rate, battery and lost samples from `/imu/status` |
| Plot | The 5 arm joint angles from `/joint_states` |
| Raw messages | The hand board's orientation quaternion |

The arm follows the real arm: `fyp_arm`'s driver publishes the measured angles on `/joint_states`. Control and calibration are in the Arm Console (`docs/arm.md`).

## Changing the layout

Edit the layout in the browser and use it as is, or export it (Layouts, then Export) and save it
over `tools/dashboard/fyp_dashboard.json`, then run `tools/monitor.sh start` again. A browser
that already has the layout keeps its own copy, so pick the new one from the Layouts menu.

## Notes

- The dashboard uses `fyp_monitor/urdf/dofbot_light.urdf`. It is Yahboom's `dofbot.urdf` with
  the meshes simplified in MeshLab (max surface error under 0.9 mm, 85 MB down to 7.7 MB),
  because the 38 MB base mesh is too large to send through the bridge. Joints and links are
  unchanged. Yahboom's kinematics service still uses their original file.
- The layout sets the 3D panel's mesh up axis to Z up. Lichtblick's default (Y up) lays every
  ROS mesh on its side.
- `foxglove_bridge` 3.x only accepts the `foxglove.sdk.v1` protocol. Lichtblick 1.32 and current
  Foxglove both support it, so the Foxglove app also works (Open connection, Foxglove WebSocket,
  `ws://yahboom.local:8765`, then import the layout file).
- The bridge listens on IPv6 as well (`address: "::"`), because macOS often resolves
  `yahboom.local` to the Pi's IPv6 address first.
- There is no password on ports 8080 and 8765. Use them on a trusted network only.

## Offline model viewer

`tools/view_urdf.sh` on the Mac opens the full-detail DOFBOT model with every joint and link
labelled and a slider per joint. It needs no Pi. The URDF and meshes are in
`description/dofbot_urdf`, copied from Yahboom's `dofbot_urdf` package in the container (the
meshes are not in git).
