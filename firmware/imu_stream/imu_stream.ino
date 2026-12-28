// Feather nRF52840 Sense: orientation streamer for the teleop IMUs.
// Fuses accel/gyro/mag and sends one line per update over BLE UART:
//   seq,qw,qx,qy,qz\n
// The same line plus roll/pitch/yaw (degrees) is printed on USB serial for debugging.
// Madgwick, Mahony, the NXP Kalman filter and two extra Madgwick copies (for tuning beta) all
// run on the same samples every update, so the active one can be switched at any time and
// any three can be compared fairly.
// Each board gets its own IMU_ID (1, 2 or 3), which sets its BLE name FYP-IMU-<id>.
//
// Commands received over BLE UART (one per line):
//   raw                     toggle raw magnetometer mode: lines become seq,mx,my,mz (uT, uncorrected).
//                           the red LED and a blue NeoPixel stay on while it is active, so the
//                           person rotating the board knows when to keep going
//   cal,ox,oy,oz,sx,sy,sz   store magnetometer calibration: corrected = (raw - o) * s
//   cal?                    reply with the stored calibration
//   bat?                    reply with bat,<millivolts>
//   mag,off / mag,on        stop or start using the magnetometer in the Madgwick and Mahony filters
//                           (off: gyro and accelerometer only, so heading comes from the gyro alone).
//                           The Kalman filter always uses it. Resets to on at power up.
//   mag?                    reply with mag,on or mag,off
//   kick,<degrees>          tilt the Madgwick filters' estimate by this angle about the board's x axis,
//                           to measure how fast each beta pulls it back. The board itself does not move
//   kick,<degrees>,h        turn the estimate's heading by this angle about the vertical instead, to
//                           measure how fast the compass pulls heading back
//   field?                  reply with field,<strength uT>,<dip degrees> of the calibrated magnetic
//                           field (smoothed). Nearby motors and metal change both
//   track,on / track,off    automatic gyro offset tracking (on at power up): whenever the board has been
//                           still for TRACK_STILL_S, the offset moves a little toward the average gyro
//                           reading, so it follows slow changes such as temperature
//   bias?                   reply with bias,<x>,<y>,<z>,<still> (offset in deg/s, still 1 if tracking
//                           is currently updating)
//   temp?                   reply with temp,<degrees C> from the accelerometer and gyro chip (smoothed)
//   gyrocal                 measure the gyro offset again over GYROCAL_S seconds while streaming continues.
//                           The board must be held still: it replies gyrocal,<x>,<y>,<z>,<sd> (offset and
//                           the largest standard deviation of the three axes, deg/s) when done, or
//                           gyrocal,moved,<sd> and keeps the old offset if the readings varied too much
//   led,<0-255>             brightness of the green running light (LED_LEVEL at power up), 0 turns it off
// The NeoPixel shows dim green while running, red while the battery is low (below BAT_LOW_MV, cleared
// above BAT_OK_MV) and blue in raw mode.
//   filter,<name>           stream from madgwick, mahony, kalman, madgwick_b or madgwick_c
//   beta,<name>,<value>     set beta of one of the Madgwick filters
//   compare[,<a>,<b>,<c>]   toggle compare mode (optionally choosing the three filters, default
//                           madgwick,mahony,kalman): lines become seq then roll,pitch,yaw of each
//                           chosen filter, in tenths of a degree, at COMPARE_HZ
// The calibration is kept in internal flash, so each board keeps its own across power cycles.

#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <Adafruit_LSM6DS33.h>
#include <Adafruit_LSM6DS3TRC.h>
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_AHRS.h>
#include <Adafruit_NeoPixel.h>

// Override per board at build time: --build-property compiler.cpp.extra_flags=-DIMU_ID=2
#ifndef IMU_ID
#define IMU_ID 1
#endif

const float FILTER_HZ = 100.0f;  // fusion update rate
const float SEND_HZ = 50.0f;     // BLE send rate
const float COMPARE_HZ = 25.0f;  // BLE send rate in compare mode (lines are longer)
const int GYRO_BIAS_SAMPLES = 200;
const float GYROCAL_S = 10.0f;        // length of a gyrocal measurement
const float GYROCAL_MAX_SD = 0.5f;  // deg/s: readings varying more than this mean the board moved
// Automatic gyro offset tracking. Stillness is judged over windows of TRACK_WINDOW samples: the gyro and
// accelerometer must both vary less than the limits below, and the gyro average must be close to the
// current offset, for TRACK_STILL_S in a row. The offset then moves toward each window's average with a
// time constant of TRACK_TAU_S.
const int TRACK_WINDOW = 50;               // 0.5 s at FILTER_HZ
const float TRACK_STILL_S = 1.0f;
const float TRACK_TAU_S = 10.0f;
const float TRACK_GYRO_SD = 0.6f;          // deg/s
const float TRACK_ACCEL_SD = 0.01f;        // g
const float TRACK_MAX_STEP = 1.5f;         // deg/s between the window average and the offset
const uint32_t BAT_CHECK_MS = 5000;
const int BAT_LOW_MV = 3500;  // about 10-15% left on a LiPo
const int BAT_OK_MV = 3600;   // hysteresis so the warning doesn't flicker

Adafruit_NeoPixel pixel(1, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

Adafruit_LSM6DS33 lsm6ds33;
Adafruit_LSM6DS3TRC lsm6ds3trc;
Adafruit_LSM6DS *imu = nullptr;
Adafruit_LIS3MDL mag;
Adafruit_Madgwick madgwick, madgwickB, madgwickC;
Adafruit_Mahony mahony;
Adafruit_NXPSensorFusion kalman;
const int NUM_FILTERS = 5;
Adafruit_AHRS_FusionInterface *filters[NUM_FILTERS] = {&madgwick, &mahony, &kalman, &madgwickB, &madgwickC};
const char *FILTER_NAMES[NUM_FILTERS] = {"madgwick", "mahony", "kalman", "madgwick_b", "madgwick_c"};
Adafruit_Madgwick *madgwicks[NUM_FILTERS] = {&madgwick, nullptr, nullptr, &madgwickB, &madgwickC};
const int NUM_COMPARED = 3;
int compared[NUM_COMPARED] = {0, 1, 2};
BLEUart bleuart;

using namespace Adafruit_LittleFS_Namespace;
const char *CAL_FILE = "/magcal";

float gyroBias[3] = {0, 0, 0};
float magOffset[3] = {0, 0, 0};
float magScale[3] = {1, 1, 1};
bool rawMode = false;
bool compareMode = false;
bool useMag = true;
float tempC = 0;       // chip temperature, smoothed over about 0.5 s
float fieldUT = 0;     // magnetic field strength, smoothed over about 0.1 s
float fieldDip = 0;    // angle of the field below the horizontal, smoothed the same way
bool tempStarted = false;
bool trackOn = true;
bool trackStill = false;   // true while tracking is updating the offset
double trackSum[6], trackSumSq[6];
int trackCount = 0, trackStillWindows = 0;
int gyroCalLeft = 0;  // samples still to take for a running gyrocal
double gyroCalSum[3], gyroCalSumSq[3];
bool batteryLow = false;
const uint8_t LED_LEVEL = 20;  // about half as bright as the bootloader's green
uint8_t ledLevel = LED_LEVEL;
int active = 0;  // index into filters
uint32_t updateMicros = 0;  // time taken by the last sensor read + all filter updates
uint32_t seq = 0;

void loadMagCal() {
  File f(InternalFS);
  if (!f.open(CAL_FILE, FILE_O_READ)) return;
  float v[6];
  if (f.read(v, sizeof(v)) == sizeof(v)) {
    memcpy(magOffset, v, sizeof(magOffset));
    memcpy(magScale, v + 3, sizeof(magScale));
  }
  f.close();
}

void saveMagCal() {
  // FILE_O_WRITE appends, so remove the old file first.
  InternalFS.remove(CAL_FILE);
  File f(InternalFS);
  if (!f.open(CAL_FILE, FILE_O_WRITE)) return;
  float v[6];
  memcpy(v, magOffset, sizeof(magOffset));
  memcpy(v + 3, magScale, sizeof(magScale));
  f.write((uint8_t *)v, sizeof(v));
  f.close();
}

void replyMagCal() {
  char line[96];
  int n = snprintf(line, sizeof(line), "cal,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f\n",
                   magOffset[0], magOffset[1], magOffset[2],
                   magScale[0], magScale[1], magScale[2]);
  bleuart.write((uint8_t *)line, n);
}

int filterIndex(const char *name) {
  for (int i = 0; i < NUM_FILTERS; i++) {
    if (strcmp(name, FILTER_NAMES[i]) == 0) return i;
  }
  return -1;
}

// VBAT goes through a 1:2 divider to A6. Read it against the 3.0 V internal reference.
int readBatteryMv() {
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  delay(1);
  int raw = analogRead(PIN_VBAT);
  analogReference(AR_DEFAULT);
  analogReadResolution(10);
  return raw * 3000 * 2 / 4096;
}

void updatePixel() {
  pixel.setPixelColor(0, rawMode      ? pixel.Color(0, 0, 120)
                         : batteryLow ? pixel.Color(40, 0, 0)
                                      : pixel.Color(0, ledLevel, 0));
  pixel.show();
}

void checkBattery() {
  static uint32_t last = 0;
  if (millis() - last < BAT_CHECK_MS) return;
  last = millis();
  int mv = readBatteryMv();
  batteryLow = batteryLow ? mv < BAT_OK_MV : mv < BAT_LOW_MV;
  // Refreshed every check: the first update after a flash can be missed, which left the
  // bootloader's bright green on.
  updatePixel();
}

void handleCommand(char *cmd) {
  if (strcmp(cmd, "raw") == 0) {
    rawMode = !rawMode;
    digitalWrite(LED_RED, rawMode ? HIGH : LOW);
    // The NeoPixel is far easier to see than the red LED: blue while recording.
    updatePixel();
  } else if (strncmp(cmd, "led,", 4) == 0) {
    ledLevel = (uint8_t)constrain(atoi(cmd + 4), 0, 255);
    updatePixel();
    char line[16];
    int n = snprintf(line, sizeof(line), "led,%d\n", ledLevel);
    bleuart.write((uint8_t *)line, n);
  } else if (strcmp(cmd, "compare") == 0) {
    compareMode = !compareMode;
  } else if (strncmp(cmd, "compare,", 8) == 0) {
    int chosen[NUM_COMPARED];
    char *name = strtok(cmd + 8, ",");
    for (int i = 0; i < NUM_COMPARED; i++, name = strtok(nullptr, ",")) {
      if (!name || (chosen[i] = filterIndex(name)) < 0) return;
    }
    memcpy(compared, chosen, sizeof(compared));
    compareMode = true;
  } else if (strncmp(cmd, "filter,", 7) == 0) {
    int i = filterIndex(cmd + 7);
    if (i >= 0) active = i;
  } else if (strncmp(cmd, "beta,", 5) == 0) {
    char *name = strtok(cmd + 5, ",");
    char *value = strtok(nullptr, ",");
    int i = name ? filterIndex(name) : -1;
    if (i >= 0 && madgwicks[i] && value) madgwicks[i]->setBeta(strtof(value, nullptr));
  } else if (strcmp(cmd, "bat?") == 0) {
    char line[24];
    int n = snprintf(line, sizeof(line), "bat,%d\n", readBatteryMv());
    bleuart.write((uint8_t *)line, n);
  } else if (strcmp(cmd, "mag,off") == 0 || strcmp(cmd, "mag,on") == 0 || strcmp(cmd, "mag?") == 0) {
    if (cmd[3] == ',') useMag = strcmp(cmd + 4, "on") == 0;
    const char *reply = useMag ? "mag,on\n" : "mag,off\n";
    bleuart.write((const uint8_t *)reply, strlen(reply));
  } else if (strncmp(cmd, "kick,", 5) == 0) {
    char *rest;
    float half = strtof(cmd + 5, &rest) * DEG_TO_RAD / 2;
    bool heading = strcmp(rest, ",h") == 0;
    float c = cosf(half), sn = sinf(half);
    for (int i = 0; i < NUM_FILTERS; i++) {
      if (!madgwicks[i]) continue;
      float w, x, y, z;
      madgwicks[i]->getQuaternion(&w, &x, &y, &z);
      if (heading) {
        // (cos, 0, 0, sin) * q: a rotation about the vertical, which only changes heading
        madgwicks[i]->setQuaternion(c * w - sn * z, c * x - sn * y, c * y + sn * x, c * z + sn * w);
      } else {
        // q * (cos, sin, 0, 0): a rotation about the board's own x axis
        madgwicks[i]->setQuaternion(w * c - x * sn, x * c + w * sn, y * c + z * sn, z * c - y * sn);
      }
    }
    const char *reply = "kick,done\n";
    bleuart.write((const uint8_t *)reply, strlen(reply));
  } else if (strcmp(cmd, "track,on") == 0 || strcmp(cmd, "track,off") == 0) {
    trackOn = strcmp(cmd + 6, "on") == 0;
    trackStill = false;
    trackStillWindows = 0;
    const char *reply = trackOn ? "track,on\n" : "track,off\n";
    bleuart.write((const uint8_t *)reply, strlen(reply));
  } else if (strcmp(cmd, "bias?") == 0) {
    char line[64];
    int n = snprintf(line, sizeof(line), "bias,%.4f,%.4f,%.4f,%d\n", gyroBias[0] * SENSORS_RADS_TO_DPS,
                     gyroBias[1] * SENSORS_RADS_TO_DPS, gyroBias[2] * SENSORS_RADS_TO_DPS, trackStill ? 1 : 0);
    bleuart.write((uint8_t *)line, n);
  } else if (strcmp(cmd, "field?") == 0) {
    char line[40];
    int n = snprintf(line, sizeof(line), "field,%.2f,%.2f\n", fieldUT, fieldDip);
    bleuart.write((uint8_t *)line, n);
  } else if (strcmp(cmd, "temp?") == 0) {
    char line[24];
    int n = snprintf(line, sizeof(line), "temp,%.2f\n", tempC);
    bleuart.write((uint8_t *)line, n);
  } else if (strcmp(cmd, "gyrocal") == 0) {
    gyroCalLeft = (int)(GYROCAL_S * FILTER_HZ);
    for (int i = 0; i < 3; i++) {
      gyroCalSum[i] = 0;
      gyroCalSumSq[i] = 0;
    }
  } else if (strcmp(cmd, "cal?") == 0) {
    replyMagCal();
  } else if (strncmp(cmd, "cal,", 4) == 0) {
    // strtof, not sscanf: the nano C library's scanf has no float support.
    float v[6];
    char *p = cmd + 4, *end;
    for (int i = 0; i < 6; i++) {
      v[i] = strtof(p, &end);
      if (end == p || (i < 5 && *end != ',')) return;
      p = end + 1;
    }
    memcpy(magOffset, v, sizeof(magOffset));
    memcpy(magScale, v + 3, sizeof(magScale));
    saveMagCal();
    replyMagCal();
  }
}

void readCommands() {
  static char cmd[96];
  static int len = 0;
  while (bleuart.available()) {
    char c = bleuart.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        cmd[len] = 0;
        handleCommand(cmd);
        len = 0;
      }
    } else if (len < (int)sizeof(cmd) - 1) {
      cmd[len++] = c;
    }
  }
}

void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

void halt(const char *msg) {
  while (true) {
    Serial.println(msg);
    delay(1000);
  }
}

// Averages the gyro while the board is held still, so the filter starts without drift.
void calibrateGyro() {
  sensors_event_t a, g, t;
  for (int i = 0; i < GYRO_BIAS_SAMPLES; i++) {
    imu->getEvent(&a, &g, &t);
    gyroBias[0] += g.gyro.x;
    gyroBias[1] += g.gyro.y;
    gyroBias[2] += g.gyro.z;
    delay(5);
  }
  for (int i = 0; i < 3; i++) gyroBias[i] /= GYRO_BIAS_SAMPLES;
}

// Automatic gyro offset tracking (see TRACK_* above). Gyro values are in rad/s, accel in m/s^2.
void trackGyroBias(const sensors_event_t &g, const sensors_event_t &a) {
  float v[6] = {g.gyro.x, g.gyro.y, g.gyro.z, a.acceleration.x / SENSORS_GRAVITY_STANDARD,
                a.acceleration.y / SENSORS_GRAVITY_STANDARD, a.acceleration.z / SENSORS_GRAVITY_STANDARD};
  for (int i = 0; i < 6; i++) {
    trackSum[i] += v[i];
    trackSumSq[i] += (double)v[i] * v[i];
  }
  if (++trackCount < TRACK_WINDOW) return;
  bool still = true;
  float mean[3];
  for (int i = 0; i < 6; i++) {
    double m = trackSum[i] / trackCount;
    double var = trackSumSq[i] / trackCount - m * m;
    float sd = sqrt(var > 0 ? var : 0);
    if (i < 3) {
      mean[i] = m;
      if (sd * SENSORS_RADS_TO_DPS > TRACK_GYRO_SD || fabsf(mean[i] - gyroBias[i]) * SENSORS_RADS_TO_DPS > TRACK_MAX_STEP)
        still = false;
    } else if (sd > TRACK_ACCEL_SD) {
      still = false;
    }
    trackSum[i] = trackSumSq[i] = 0;
  }
  trackCount = 0;
  trackStillWindows = still ? trackStillWindows + 1 : 0;
  trackStill = trackStillWindows * TRACK_WINDOW >= TRACK_STILL_S * FILTER_HZ;
  if (trackStill) {
    float k = (TRACK_WINDOW / FILTER_HZ) / TRACK_TAU_S;
    for (int i = 0; i < 3; i++) gyroBias[i] += k * (mean[i] - gyroBias[i]);
  }
}

// A reset in the middle of an I2C read (e.g. reflashing while the battery keeps the sensors
// powered) can leave a sensor holding SDA low. Clocking SCL lets it finish and release the bus.
void recoverI2C() {
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP);
  pinMode(PIN_WIRE_SCL, OUTPUT);
  for (int i = 0; i < 9 && digitalRead(PIN_WIRE_SDA) == LOW; i++) {
    digitalWrite(PIN_WIRE_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_WIRE_SCL, HIGH);
    delayMicroseconds(10);
  }
  // STOP condition: SDA low -> high while SCL is high.
  pinMode(PIN_WIRE_SDA, OUTPUT);
  digitalWrite(PIN_WIRE_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_WIRE_SDA, HIGH);
  delayMicroseconds(10);
  pinMode(PIN_WIRE_SDA, INPUT);
  pinMode(PIN_WIRE_SCL, INPUT);
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  recoverI2C();
  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_RED, LOW);
  pixel.begin();
  delay(2);
  updatePixel();

  // Board revisions ship with either an LSM6DS33 or an LSM6DS3TR-C.
  if (lsm6ds33.begin_I2C()) imu = &lsm6ds33;
  else if (lsm6ds3trc.begin_I2C()) imu = &lsm6ds3trc;
  else halt("No LSM6DS accel/gyro found");
  if (!mag.begin_I2C()) halt("No LIS3MDL magnetometer found");

  imu->setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  // 500 dps saturated during fast waving, leaving the heading off for several seconds.
  imu->setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  imu->setAccelDataRate(LSM6DS_RATE_208_HZ);
  imu->setGyroDataRate(LSM6DS_RATE_208_HZ);
  mag.setPerformanceMode(LIS3MDL_HIGHMODE);
  mag.setDataRate(LIS3MDL_DATARATE_155_HZ);
  mag.setRange(LIS3MDL_RANGE_4_GAUSS);

  InternalFS.begin();
  loadMagCal();

  Serial.println(imu == &lsm6ds33 ? "IMU: LSM6DS33" : "IMU: LSM6DS3TR-C");
  Serial.println("Calibrating gyro, keep still...");
  calibrateGyro();
  for (int i = 0; i < NUM_FILTERS; i++) filters[i]->begin(FILTER_HZ);
  // 0.1: on the DOFBOT with the compass off, moving error roughly halved against 0.5, and a 30 degree
  // error still recovers in 2.6 s (docs/imu_notes.md, Tuning on the DOFBOT). 0.5 was chosen earlier for
  // fast settling with the compass on.
  madgwick.setBeta(0.1f);

  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  char name[16];
  snprintf(name, sizeof(name), "FYP-IMU-%d", IMU_ID);
  Bluefruit.setName(name);
  bleuart.begin();
  startAdvertising();
  Serial.print("Advertising as ");
  Serial.println(name);
}

void loop() {
  readCommands();
  checkBattery();

  // Advance by a fixed period (not to `now`) so the rate doesn't slip below target.
  static uint32_t lastFilter = micros(), tick = 0;
  const uint32_t period = 1e6 / FILTER_HZ;
  if (micros() - lastFilter < period) return;
  lastFilter += period;

  uint32_t start = micros();
  sensors_event_t a, g, t, m;
  imu->getEvent(&a, &g, &t);
  mag.getEvent(&m);
  float mx = (m.magnetic.x - magOffset[0]) * magScale[0];
  float my = (m.magnetic.y - magOffset[1]) * magScale[1];
  float mz = (m.magnetic.z - magOffset[2]) * magScale[2];
  // Adafruit AHRS takes gyro in deg/s, accel in g (the Kalman filter needs g) and mag in uT.
  // Madgwick and Mahony fall back to gyro and accelerometer only when all three mag values are 0.
  for (int i = 0; i < NUM_FILTERS; i++) {
    bool magOn = useMag || filters[i] == &kalman;
    filters[i]->update((g.gyro.x - gyroBias[0]) * SENSORS_RADS_TO_DPS,
                       (g.gyro.y - gyroBias[1]) * SENSORS_RADS_TO_DPS,
                       (g.gyro.z - gyroBias[2]) * SENSORS_RADS_TO_DPS,
                       a.acceleration.x / SENSORS_GRAVITY_STANDARD,
                       a.acceleration.y / SENSORS_GRAVITY_STANDARD,
                       a.acceleration.z / SENSORS_GRAVITY_STANDARD,
                       magOn ? mx : 0.0f, magOn ? my : 0.0f, magOn ? mz : 0.0f);
  }
  updateMicros = micros() - start;
  // A flag, not NAN, marks the first sample: isnan() never matched in this build.
  tempC = tempStarted ? tempC + 0.02f * (t.temperature - tempC) : t.temperature;
  float strength = sqrtf(mx * mx + my * my + mz * mz);
  float accel = sqrtf(a.acceleration.x * a.acceleration.x + a.acceleration.y * a.acceleration.y +
                      a.acceleration.z * a.acceleration.z);
  // The accelerometer points up when still, so a field pointing down has a negative dot product.
  float dip = (strength > 0 && accel > 0)
                  ? -asinf((mx * a.acceleration.x + my * a.acceleration.y + mz * a.acceleration.z) /
                           (strength * accel)) * RAD_TO_DEG
                  : 0;
  fieldUT = tempStarted ? fieldUT + 0.1f * (strength - fieldUT) : strength;
  fieldDip = tempStarted ? fieldDip + 0.1f * (dip - fieldDip) : dip;
  tempStarted = true;
  if (trackOn && gyroCalLeft == 0) trackGyroBias(g, a);

  if (gyroCalLeft > 0) {
    float raw[3] = {g.gyro.x, g.gyro.y, g.gyro.z};
    for (int i = 0; i < 3; i++) {
      gyroCalSum[i] += raw[i];
      gyroCalSumSq[i] += (double)raw[i] * raw[i];
    }
    if (--gyroCalLeft == 0) {
      int samples = (int)(GYROCAL_S * FILTER_HZ);
      float sd = 0;
      for (int i = 0; i < 3; i++) {
        double mean = gyroCalSum[i] / samples;
        double var = gyroCalSumSq[i] / samples - mean * mean;
        sd = max(sd, (float)(sqrt(var > 0 ? var : 0) * SENSORS_RADS_TO_DPS));
      }
      char reply[80];
      int len;
      if (sd > GYROCAL_MAX_SD) {
        len = snprintf(reply, sizeof(reply), "gyrocal,moved,%.3f\n", sd);
      } else {
        for (int i = 0; i < 3; i++) gyroBias[i] = gyroCalSum[i] / samples;
        len = snprintf(reply, sizeof(reply), "gyrocal,%.4f,%.4f,%.4f,%.3f\n", gyroBias[0] * SENSORS_RADS_TO_DPS,
                       gyroBias[1] * SENSORS_RADS_TO_DPS, gyroBias[2] * SENSORS_RADS_TO_DPS, sd);
      }
      if (Bluefruit.connected()) bleuart.write((uint8_t *)reply, len);
    }
  }

  tick++;
  char line[96];
  int n;
  if (compareMode) {
    if (tick % (int)(FILTER_HZ / COMPARE_HZ) != 0) return;
    n = snprintf(line, sizeof(line), "%lu", (unsigned long)seq++);
    for (int i = 0; i < NUM_COMPARED; i++) {
      Adafruit_AHRS_FusionInterface *f = filters[compared[i]];
      n += snprintf(line + n, sizeof(line) - n, ",%d,%d,%d",
                    (int)lroundf(f->getRoll() * 10),
                    (int)lroundf(f->getPitch() * 10),
                    (int)lroundf(f->getYaw() * 10));
    }
    n += snprintf(line + n, sizeof(line) - n, "\n");
    if (Bluefruit.connected()) bleuart.write((uint8_t *)line, n);
    Serial.printf("%.*s,us=%lu\n", n - 1, line, (unsigned long)updateMicros);
    return;
  }

  if (tick % (int)(FILTER_HZ / SEND_HZ) != 0) return;

  if (rawMode) {
    n = snprintf(line, sizeof(line), "%lu,%.2f,%.2f,%.2f\n",
                 (unsigned long)seq++, m.magnetic.x, m.magnetic.y, m.magnetic.z);
    if (Bluefruit.connected()) bleuart.write((uint8_t *)line, n);
    return;
  }

  Adafruit_AHRS_FusionInterface *filter = filters[active];
  float qw, qx, qy, qz;
  filter->getQuaternion(&qw, &qx, &qy, &qz);
  n = snprintf(line, sizeof(line), "%lu,%.4f,%.4f,%.4f,%.4f\n",
               (unsigned long)seq++, qw, qx, qy, qz);
  if (Bluefruit.connected()) bleuart.write((uint8_t *)line, n);

  Serial.printf("%.*s,rpy=%.1f,%.1f,%.1f,%s,us=%lu\n", n - 1, line,
                filter->getRoll(), filter->getPitch(), filter->getYaw(),
                FILTER_NAMES[active], (unsigned long)updateMicros);
}
