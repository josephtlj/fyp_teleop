# IMU notes

Notes on the three Adafruit Feather nRF52840 Sense boards: firmware, calibration, and test results from 22-23 Oct 2026. Raw recordings are in `~/fyp_data/imu/` on the Pi (backed up to `~/fyp_backup/fyp_data/imu/` on the Mac).

## Hardware

- 3 × Feather nRF52840 Sense, each with a 490 mAh LiPo fixed to the board with blu-tack.
- Accel/gyro: LSM6DS33 (board 1 confirmed. The firmware also supports the LSM6DS3TR-C used on newer revisions). Magnetometer: LIS3MDL.
- Boards advertise over BLE as `FYP-IMU-1`, `FYP-IMU-2`, `FYP-IMU-3`.

## Firmware (`firmware/imu_stream`)

- Sensors read at 100 Hz, fused with Madgwick (β = 0.5), sent at 50 Hz over BLE UART (Nordic UART Service) as `seq,qw,qx,qy,qz\n`.
- Gyro bias is measured at boot over 200 samples, so boards should be still for about 1 s after powering on.
- Gyro range 2000 dps, accel ±4 g, magnetometer ±4 gauss.
- Mahony, the NXP Kalman filter and two extra Madgwick instances run on the same samples, so filters can be switched or compared without reflashing.
- Magnetometer calibration (offset + per-axis scale) is stored in internal flash and survives reflashing and power loss.
- LEDs: red LED + blue NeoPixel while recording calibration data. NeoPixel red when the battery is below 3.5 V (clears above 3.6 V, not yet tested on a real low battery).
- An I2C bus recovery runs at boot. Without it, reflashing while the battery kept the sensors powered could leave the bus stuck and the board hung at sensor init.

BLE commands (one per line. The board's RX characteristic takes at most 20 bytes per write, so longer commands must be sent in chunks):

| Command | Effect |
|---|---|
| `raw` | Toggle raw magnetometer stream `seq,mx,my,mz` (µT) |
| `cal,ox,oy,oz,sx,sy,sz` | Store calibration: corrected = (raw − o) × s |
| `cal?` | Reply `cal,...` with the stored calibration |
| `bat?` | Reply `bat,<mV>` |
| `filter,<name>` | Stream from `madgwick`, `mahony`, `kalman`, `madgwick_b` or `madgwick_c` |
| `beta,<name>,<value>` | Set β of a Madgwick instance |
| `compare[,a,b,c]` | Toggle compare mode: roll/pitch/yaw of three filters in tenths of a degree, 25 Hz |
| `mag,off` / `mag,on` | Stop or start using the magnetometer in Madgwick and Mahony (off: heading from the gyro alone). Resets to on at power up. Replies `mag,off` or `mag,on` |
| `mag?` | Reply `mag,on` or `mag,off` |
| `kick,<deg>` | Tilt the Madgwick filters' estimate by this angle about the board's x axis (the board does not move), to measure recovery. Replies `kick,done` |
| `led,<0-255>` | Brightness of the NeoPixel's dim green running light (20 at power up, 0 turns it off). It shows red while the battery is low and blue in raw mode |
| `track,on` / `track,off` | Automatic gyro offset tracking, on at power up. While the board has been still for 1 s (gyro and accelerometer quiet, gyro average within 1.5 deg/s of the offset), the offset moves toward the gyro average with a 10 s time constant |
| `bias?` | Reply `bias,x,y,z,still` with the current gyro offset (deg/s) and 1 if tracking is updating it |
| `kick,<deg>,h` | Turn the estimate's heading by this angle about the vertical instead, to measure how fast the compass corrects heading |
| `field?` | Reply `field,<µT>,<dip°>`: strength and dip of the calibrated magnetic field, smoothed over about 0.1 s. Nearby motors and metal change both |
| `temp?` | Reply `temp,<°C>` from the accelerometer and gyro chip, smoothed over about 0.5 s |
| `gyrocal` | Measure the gyro offset again over 10 s while streaming. Hold the board still. Replies `gyrocal,x,y,z,sd` (deg/s), or `gyrocal,moved,sd` and keeps the old offset if the readings varied by more than 0.5 deg/s |

If a board ignores the upload (the 1200 baud reset fails), double press its reset button to enter the bootloader (the FTHR840BOOT drive appears) and upload again.

Build and flash (on the Mac). `LC_ALL` must be UTF-8 or Adafruit's packaging tool fails:

```sh
export LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
arduino-cli compile -b adafruit:nrf52:feather52840sense \
  --build-property "compiler.cpp.extra_flags=-DIMU_ID=2" --build-path /tmp/build2 firmware/imu_stream
arduino-cli upload -b adafruit:nrf52:feather52840sense -p /dev/cu.usbmodem1101 \
  --input-dir /tmp/build2 firmware/imu_stream
```

Libraries: Adafruit LSM6DS, LIS3MDL, AHRS, Unified Sensor, NeoPixel. Board package `adafruit:nrf52` 1.7.0.

## Pi scripts (`host/`)

Run on the Pi host (not in the container) with the venv at `~/fyp_venv` (`python3 -m venv ~/fyp_venv && ~/fyp_venv/bin/pip install bleak`).

| Script | Purpose |
|---|---|
| `ble_imu_test.py` | One board: rate, packet loss, drift, optional CSV |
| `mag_calibrate.py` | Record raw magnetometer, fit, check quality, store on the board, can refit an earlier CSV |
| `filter_compare.py` | Record three filters side by side from one board |
| `multi_imu_record.py` | Record all boards together in a common time window |

## Magnetometer calibration

Procedure: start `mag_calibrate.py`. When the blue light comes on, unplug the USB, move away from the laptop, and keep turning the board continuously (tip, roll, flip, spin) until the light goes off. The first 10 s are discarded. A fit is stored only if every axis is well covered and the corrected field strength varies by less than ±6 %.

Results (spread of corrected field strength, lower is better):

| Board | Fit | Offset (µT) |
|---|---|---|
| 1 | ±2.8 % | 37.5, −39.1, −19.4 |
| 2 | ±2.2 % | −1.5, −8.4, 9.6 |
| 3 | ±3.0 % | 27.9, −24.9, −15.5 |

On 2026-12-29 boards 2 and 3 swapped firmware IDs to match their labels: the board that used to stream as FYP-IMU-3 is now FYP-IMU-2 and the other way round. The calibration is stored on each board and moved with it, so the rows above follow the current names.

A full ellipsoid fit gave no improvement over the per-axis model (board 1: 2.7 % vs 2.8 %).

Lessons from failed attempts:

- The battery must be fixed to the board. A loose battery changes the distortion as the board turns, and no single correction fits.
- Calibration needs continuous rotation through all directions. Holding a few poses, or moving the board through space without changing its orientation, does not work.
- The laptop's field near the USB port (≈49-62 µT vs ≈37 µT elsewhere) ruins the fit if those samples are included, hence the 10 s discard.
- Dropping a board can shift the battery and invalidate its calibration.

## Test results

### Single board, before vs after calibration (board 1, Madgwick β = 0.1)

| | Before | After |
|---|---|---|
| Heading change while tilting forward | 9° | 0.3° |
| Creep after a 90° turn | 20° | 4.5° |
| Overshoot turning back | 18° | none |

Still for 2 min: < 0.3° drift on all axes. BLE: 50 Hz, 0 lost packets in 30 s.

### Filter comparison (board 1, same samples, library defaults)

| | Madgwick | Mahony | NXP Kalman |
|---|---|---|---|
| Heading drift while still | 0.2-0.6° | 0.2-1.0° | 2.2-3.7° |
| Creep after slow turn | 0.2° | 2.8° | 1.4° |
| Heading settle after waving | 6.8 s | 8.5 s | 18.5 s |
| Tilt settle after waving | 4.0 s | 8.2 s | 17.8 s |
| Max tilt error after waving | 4° | 5° | 25° |

All three filters together take 2.9 ms per 100 Hz update. With default settings Madgwick performed best. The Kalman filter's defaults are tuned for NXP's sensors and would need sensor-specific tuning to compete.

### Madgwick β (board 1, same samples)

| β | Heading error after waving | Settle to 1° | Sample-to-sample jitter | 90 s wander |
|---|---|---|---|---|
| 0.1 | 27° | 6.3 s | 0.02° | 1.2° |
| 0.25 | 16° | 2.1 s | 0.03° | 1.5° |
| 0.5 | 8° | 0.6 s | 0.04° | 1.7° |

β = 0.5 chosen. Raising the gyro range from 500 to 2000 dps did not change settle time (6.9 s vs 6.3 s). The error after fast waving comes from gyro scale error accumulating, not saturation.

### Three-board consistency (boards packed rigidly in a padded box, 4 min)

Disagreement between boards' relative orientation, by rotation speed:

| Rotation speed | Mean | 95th percentile |
|---|---|---|
| Still (< 5°/s) | 0.5° | 0.9° |
| 5-50°/s | 2.2° | 5.5° |
| 50-150°/s | 4.3° | 8.7° |
| 150-250°/s | 4.9° | 9.4° |

After ~90 s of vigorous motion the boards returned to within ~1° of each other. Shifting the boards' timelines against each other did not reduce the disagreement, so it is not a timing artefact. A likely cause is β = 0.5 weighting the accelerometer heavily while each board feels different linear acceleration during fast rotation. An adaptive β is the planned fix if it matters for teleop. 1 lost packet out of ~36,000.

## Open items

- Accuracy against a ground truth is untested: strap a board to the DOFBOT and command known servo angles.
- Heading accuracy near the arm's motors is untested.
- Heading shifts ≈4-5° when a board is tilted (residual magnetometer error).
- Low-battery warning not yet seen on a real low battery.
- The Pi's BLE connect occasionally needs a retry. The scripts in `host/` retry up to 3 times per attempt.

## Tuning on the DOFBOT (2026-12-28, IMU 1, compass off)

IMU 1 tied to the closed gripper, arm in the folded IMU pose, smooth test moves, tilt only scoring.

| β | Shoulder still / 15 / 30 / 45 deg/s | Elbow still / 15 / 30 / 45 deg/s | Back within 1° after a 30° kick |
|---|---|---|---|
| 0.05 | 0.3 / 0.5 / 0.8 / 1.0° | 0.3 / 0.7 / 1.3 / 1.5° | 5.3 s |
| 0.1 (firmware default) | 0.3 / 0.7 / 1.0 / 1.2° | 0.4 / 0.7 / 1.1 / 1.5° | 2.6 s |
| 0.15 | 0.3 / 0.7 / 0.9 / 1.4° | 0.4 / 1.0 / 1.6 / 2.6° | |
| 0.5 (default before 2026-12-28) | 0.3 / 1.3 / 1.6 / 2.6° | 0.4 / 1.5 / 2.0 / 2.9° | 0.5 s |
| 1.0 | 0.3 / 2.0 / 2.8 / 2.8° | 0.3 / 2.5 / 3.1 / 3.5° | |

A lower β trusts the gyro more while the arm accelerates, so moving error roughly halves from 0.5 to 0.1. The correction rate is about 2β rad/s (5.7 deg/s at 0.05), far above the gyro drift after `gyrocal`.

The gyro offset changes with temperature: on the z axis it was -5.55 deg/s at 26.7 °C and -5.92 deg/s about 1.5 °C warmer, just after flashing with USB connected. With the compass off, a `gyrocal` taken while the board warms or cools leaves a heading drift of up to about 0.7 deg/s. Calibrate only once the temperature (`temp?`) has settled.

The finger warming test (26.5 to 30.0 °C and back) gave offset slopes of about -0.02 (x), -0.07 (y) and +0.07 (z) deg/s per °C. The two point z comparison above was settling after a reflash, not temperature.

The gyro offset also differs between power ups (z: -5.55 deg/s at 26.7 °C in one session, -5.20 deg/s at 27.0 °C in the next) and settles during the first minute after starting. Within one session, a 0.6 °C fall moved it by under 0.05 deg/s. Automatic tracking corrects both: it removed a 0.2 deg/s startup error within about a minute. The bridge logs temperature and offsets every 2 s to `~/fyp_data/imu_thermal.csv`.

## Compass on vs off on the DOFBOT (2026-12-29, IMU 1, β 0.1, tracking on)

Same mount and pose as above, smooth test moves.

| Test | Compass on | Compass off |
|---|---|---|
| Still, 5 min | heading within ±0.7° | about 0.3°/min before tracking, held by tracking |
| Shoulder, elbow, wrist (tilt) | under 1° still, 1 to 1.4° moving | the same |
| Base still, ±30° | 2.7° RMS, worst 4.1° | 0.8° RMS |
| Base still, ±60° | 5.0° RMS, worst 6.5° | 1.1° RMS, worst 1.8° |
| 30° heading kick, back within 1° | 13 s (β 0.1), 27 s (0.05), 2.6 s (0.5) | not corrected |

With the compass on, β 0.05 and 0.5 were both worse than 0.1 on the base. While the compass corrects a heading error, the Madgwick filter also moves tilt by about 2.7°.

The measured field changes with the board's direction: 28.6 µT at base 30°, 42.8 µT at 90° and 54.3 µT at 150°, and rolling the wrist changes it by about 13 µT. An undisturbed field would stay near 42 µT. The roll result points to a source that moves with the board, most likely the gripper servo next to it, which the off arm calibration does not include. The bridge logs the field 4 times a second to `~/fyp_data/imu_field.csv`.

At ±60° the gyro alone reads within about 1% of the servo, so there is no real gyro scale error. Slow base turns at 1 and 3 deg/s with the compass off did not trigger tracking (active in 1 of 28 samples, offset unchanged).

## On the arm (2026-12-29, IMU 1 strapped to the upper arm, β 0.1, tracking on)

Pointing routine standing in one spot: front mark, 30 s of free movement, front, side mark (90° away), front, 30 s hang, front. The direction of the arm's long axis is compared between holds, so twisting the upper arm does not count. Re-pointing at a mark by hand is only good to about ±5°.

| Hold | Expected | Compass on | Compass off |
|---|---|---|---|
| Front after free movement | 0° | +10.7° | +51.2° |
| Side | -90° | -89.9° | -82° from the front hold before it |
| Front after the hang | 0° | +8.8°, back to +2.8° later | +65.6° |

Fast human movement (up to about 190 deg/s) leaves a heading error in both modes. The compass pulls it back within about 10 to 15 s, while with the compass off it stays. Gyro tracking never updated on the arm, because a body is never as still as the robot. Held in the hand away from metal, the calibrated field stayed within 35.7 to 40.0 µT in every direction, so the compass calibration is good and the disturbance on the DOFBOT comes from the arm.

