//mpu version, mpu does not have a dedicated chip , using custom filter

#include <Wire.h>
#include <math.h>
#include <SparkFun_VL53L5CX_Library.h>

// Version - must match VERSION in the viewer (index.html)
#define FW_VERSION "0.2.0"

// Serial speed. Must match the baud selected in the viewer.
#define SERIAL_BAUD 921600

//tof pins
#define SDA_TOF     4
#define SCL_TOF     5
#define LPN_PIN     19
#define I2C_SPEED_TOF 1000000UL
#define TOF_ADDR    0x29

// mpu pins
#define SDA_IMU     20
#define SCL_IMU     21
#define I2C_SPEED_IMU 400000UL
#define MPU_ADDR    0x68        // 0x69 if AD0 is tied HIGH

//registers of mpu
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_PWR_MGMT_1    0x6B
#define MPU_WHO_AM_I      0x75

// Full-scale ranges chosen below: gyro +/-500 dps, accel +/-4 g.
#define GYRO_LSB_PER_DPS  65.5f
#define ACCEL_LSB_PER_G   8192.0f

// Madgwick gain. Higher trusts the accelerometer more (faster correction,
// more jitter); lower trusts the gyro (smoother, slower to settle).
#define MADGWICK_BETA     0.10f

// IMU sample interval in microseconds (200 Hz).
#define IMU_INTERVAL_US   5000UL

// Gyro bias calibration
#define CAL_SAMPLES       500
#define CAL_MOTION_LIMIT  350    // raw counts of peak-to-peak spread allowed

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData measurementData;

bool imuAvailable = false;
bool sensorAvailable = false;
bool streaming = true;
bool sendReflectance = false;

uint8_t resolution = 8;   // 4 or 8 (zones per side)
uint8_t rangingHz = 15;
uint32_t frameSeq = 0;
uint32_t lastErrorReport = 0;

// Latest orientation, wxyz
float quatW = 1.0f, quatX = 0.0f, quatY = 0.0f, quatZ = 0.0f;

// Tare reference, wxyz. Output is conj(tare) * raw when tareActive.
bool tareActive = false;
float tareW = 1.0f, tareX = 0.0f, tareY = 0.0f, tareZ = 0.0f;

// Gyro zero offsets, raw counts
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

uint32_t lastImuMicros = 0;
uint8_t imuFailCount = 0;

// Frame assembly buffer. Worst case 8x8 with reflectance is well under 1600.
char txBuf[1600];

// Command line buffer
char cmdBuf[32];
uint8_t cmdLen = 0;

// ---------------------------------------------------------------------------
// Fast number formatting (avoids sprintf in the hot path)
// ---------------------------------------------------------------------------

static inline char *appendInt(char *p, int32_t v) {
  if (v < 0) {
    *p++ = '-';
    v = -v;
  }
  char tmp[12];
  uint8_t n = 0;
  do {
    tmp[n++] = '0' + (v % 10);
    v /= 10;
  } while (v);
  while (n) *p++ = tmp[--n];
  return p;
}

// Writes a float in [-9, 9] with 6 decimal places. Used for quaternions.
static inline char *appendFixed6(char *p, float v) {
  if (v < 0) {
    *p++ = '-';
    v = -v;
  }
  uint32_t scaled = (uint32_t)(v * 1000000.0f + 0.5f);
  p = appendInt(p, (int32_t)(scaled / 1000000UL));
  *p++ = '.';
  uint32_t frac = scaled % 1000000UL;
  for (uint32_t d = 100000UL; d > 0; d /= 10) *p++ = '0' + (char)((frac / d) % 10);
  return p;
}

static inline char *appendStr(char *p, const char *s) {
  while (*s) *p++ = *s++;
  return p;
}

// ---------------------------------------------------------------------------
// Replies
// ---------------------------------------------------------------------------

void sendStatus(const char *key, const char *value) {
  char *p = txBuf;
  p = appendStr(p, "{\"");
  p = appendStr(p, key);
  p = appendStr(p, "\":\"");
  p = appendStr(p, value);
  p = appendStr(p, "\"}\n");
  Serial.write((uint8_t *)txBuf, p - txBuf);
}

void sendIdentify() {
  char *p = txBuf;
  p = appendStr(p, "{\"id\":\"vl53l5cx\",\"v\":\"" FW_VERSION "\",\"res\":");
  p = appendInt(p, resolution);
  p = appendStr(p, ",\"hz\":");
  p = appendInt(p, rangingHz);
  p = appendStr(p, ",\"imu\":");
  p = appendInt(p, imuAvailable ? 1 : 0);
  p = appendStr(p, ",\"imuType\":\"mpu6050\",\"tof\":");
  p = appendInt(p, sensorAvailable ? 1 : 0);
  p = appendStr(p, ",\"streaming\":");
  p = appendInt(p, streaming ? 1 : 0);
  p = appendStr(p, ",\"baud\":");
  p = appendInt(p, SERIAL_BAUD);
  p = appendStr(p, "}\n");
  Serial.write((uint8_t *)txBuf, p - txBuf);
}

// ---------------------------------------------------------------------------
// MPU6050 register access, all on Wire1
// ---------------------------------------------------------------------------

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

bool mpuReadBytes(uint8_t reg, uint8_t *dst, uint8_t len) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;   // repeated start
  if (Wire1.requestFrom((uint8_t)MPU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) dst[i] = Wire1.read();
  return true;
}

// Reads accel XYZ, temperature and gyro XYZ in one 14-byte burst.
bool mpuReadMotion(int16_t *ax, int16_t *ay, int16_t *az,
                   int16_t *gx, int16_t *gy, int16_t *gz) {
  uint8_t b[14];
  if (!mpuReadBytes(MPU_ACCEL_XOUT_H, b, 14)) return false;
  *ax = (int16_t)((b[0]  << 8) | b[1]);
  *ay = (int16_t)((b[2]  << 8) | b[3]);
  *az = (int16_t)((b[4]  << 8) | b[5]);
  // b[6], b[7] are temperature; skipped
  *gx = (int16_t)((b[8]  << 8) | b[9]);
  *gy = (int16_t)((b[10] << 8) | b[11]);
  *gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

bool mpuInit() {
  uint8_t who = 0;
  if (!mpuReadBytes(MPU_WHO_AM_I, &who, 1)) return false;
  // 0x68 is the genuine MPU6050. Clones report 0x70/0x72/0x98 and behave the
  // same for our purposes, so only a total non-response is treated as fatal.
  if (who == 0x00 || who == 0xFF) return false;

  if (!mpuWrite(MPU_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
  if (!mpuWrite(MPU_PWR_MGMT_1, 0x01)) return false;  // wake, clock = gyro X PLL
  delay(10);

  mpuWrite(MPU_CONFIG, 0x03);        // DLPF: 44 Hz accel / 42 Hz gyro
  mpuWrite(MPU_SMPLRT_DIV, 0x04);    // 1 kHz / (1 + 4) = 200 Hz
  mpuWrite(MPU_GYRO_CONFIG, 0x08);   // +/- 500 dps
  mpuWrite(MPU_ACCEL_CONFIG, 0x08);  // +/- 4 g
  delay(20);
  return true;
}

// ---------------------------------------------------------------------------
// Gyro bias: average a burst of samples while the board is still.
// Returns false if the readings moved enough to suggest the board was not.
// ---------------------------------------------------------------------------

bool calibrateGyro() {
  int16_t ax, ay, az, gx, gy, gz;
  double sx = 0, sy = 0, sz = 0;
  int16_t minX = 32767, maxX = -32768;
  int16_t minY = 32767, maxY = -32768;
  int16_t minZ = 32767, maxZ = -32768;
  uint16_t good = 0;

  for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
    if (mpuReadMotion(&ax, &ay, &az, &gx, &gy, &gz)) {
      sx += gx; sy += gy; sz += gz;
      if (gx < minX) minX = gx;  if (gx > maxX) maxX = gx;
      if (gy < minY) minY = gy;  if (gy > maxY) maxY = gy;
      if (gz < minZ) minZ = gz;  if (gz > maxZ) maxZ = gz;
      good++;
    }
    delay(2);
  }
  if (good < CAL_SAMPLES / 2) return false;

  int32_t spread = max(max(maxX - minX, maxY - minY), maxZ - minZ);
  if (spread > CAL_MOTION_LIMIT) return false;   // it was moving

  gyroBiasX = (float)(sx / good);
  gyroBiasY = (float)(sy / good);
  gyroBiasZ = (float)(sz / good);
  return true;
}

// ---------------------------------------------------------------------------
// Axis remapping
//
// The viewer assumes the IMU's axes line up with the IMU board's frame, and
// applies its own fixed yaw(-90 deg) to reach the ToF sensor frame. The
// mapping below converts the MPU6050's own axes into that frame. It is
// identity by default, which is correct when the MPU6050 sits flat with its
// X arrow pointing the same way the BNO08x's did.
//
// To find your mapping: send 'd' with the board level, then tilt it nose-up,
// then roll it right, watching the accelerometer values in the device log.
// With the board level, Z should read near +1 g. Nose-up should drive X
// negative. Rolling right should drive Y negative. Swap or negate below until
// it does.
// ---------------------------------------------------------------------------

static inline void remapAxes(float &x, float &y, float &z) {
  // Example for a board mounted 90 deg rotated about Z:
  //   float t = x; x = y; y = -t;
  (void)x; (void)y; (void)z;   // identity
}

// ---------------------------------------------------------------------------
// Madgwick 6-axis filter (gyro in rad/s, accel in any consistent unit)
// ---------------------------------------------------------------------------

void madgwickUpdate(float gx, float gy, float gz,
                    float ax, float ay, float az, float dt) {
  float q1 = quatW, q2 = quatX, q3 = quatY, q4 = quatZ;

  float qDot1 = 0.5f * (-q2 * gx - q3 * gy - q4 * gz);
  float qDot2 = 0.5f * ( q1 * gx + q3 * gz - q4 * gy);
  float qDot3 = 0.5f * ( q1 * gy - q2 * gz + q4 * gx);
  float qDot4 = 0.5f * ( q1 * gz + q2 * gy - q3 * gx);

  float anorm = sqrtf(ax * ax + ay * ay + az * az);
  if (anorm > 1e-6f) {
    anorm = 1.0f / anorm;
    ax *= anorm; ay *= anorm; az *= anorm;

    float _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3, _2q4 = 2 * q4;
    float _4q1 = 4 * q1, _4q2 = 4 * q2, _4q3 = 4 * q3;
    float _8q2 = 8 * q2, _8q3 = 8 * q3;
    float q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3, q4q4 = q4 * q4;

    float s1 = _4q1 * q3q3 + _2q3 * ax + _4q1 * q2q2 - _2q2 * ay;
    float s2 = _4q2 * q4q4 - _2q4 * ax + 4 * q1q1 * q2 - _2q1 * ay
             - _4q2 + _8q2 * q2q2 + _8q2 * q3q3 + _4q2 * az;
    float s3 = 4 * q1q1 * q3 + _2q1 * ax + _4q3 * q4q4 - _2q4 * ay
             - _4q3 + _8q3 * q2q2 + _8q3 * q3q3 + _4q3 * az;
    float s4 = 4 * q2q2 * q4 - _2q2 * ax + 4 * q3q3 * q4 - _2q3 * ay;

    float snorm = sqrtf(s1 * s1 + s2 * s2 + s3 * s3 + s4 * s4);
    if (snorm > 1e-9f) {
      snorm = 1.0f / snorm;
      qDot1 -= MADGWICK_BETA * s1 * snorm;
      qDot2 -= MADGWICK_BETA * s2 * snorm;
      qDot3 -= MADGWICK_BETA * s3 * snorm;
      qDot4 -= MADGWICK_BETA * s4 * snorm;
    }
  }

  q1 += qDot1 * dt; q2 += qDot2 * dt; q3 += qDot3 * dt; q4 += qDot4 * dt;

  float qnorm = sqrtf(q1 * q1 + q2 * q2 + q3 * q3 + q4 * q4);
  if (qnorm < 1e-9f) return;                  // refuse to divide by nothing
  qnorm = 1.0f / qnorm;
  quatW = q1 * qnorm; quatX = q2 * qnorm; quatY = q3 * qnorm; quatZ = q4 * qnorm;
}

// Seeds the filter from gravity so it starts level-correct instead of
// converging from identity over several seconds. Yaw is arbitrary anyway.
void seedOrientationFromGravity() {
  int16_t ax, ay, az, gx, gy, gz;
  double sx = 0, sy = 0, sz = 0;
  uint8_t good = 0;
  for (uint8_t i = 0; i < 32; i++) {
    if (mpuReadMotion(&ax, &ay, &az, &gx, &gy, &gz)) {
      sx += ax; sy += ay; sz += az;
      good++;
    }
    delay(3);
  }
  if (good == 0) return;

  float fx = (float)(sx / good), fy = (float)(sy / good), fz = (float)(sz / good);
  remapAxes(fx, fy, fz);
  float n = sqrtf(fx * fx + fy * fy + fz * fz);
  if (n < 1e-3f) return;
  fx /= n; fy /= n; fz /= n;

  float roll  = atan2f(fy, fz);
  float pitch = atan2f(-fx, sqrtf(fy * fy + fz * fz));
  float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

  quatW = cr * cp;
  quatX = sr * cp;
  quatY = cr * sp;
  quatZ = -sr * sp;
}

// ---------------------------------------------------------------------------
// IMU polling
// ---------------------------------------------------------------------------

void readIMU() {
  if (!imuAvailable) return;

  uint32_t now = micros();
  if ((uint32_t)(now - lastImuMicros) < IMU_INTERVAL_US) return;

  float dt = (float)(uint32_t)(now - lastImuMicros) * 1e-6f;
  lastImuMicros = now;
  // A long ToF read can starve the IMU briefly. Cap the step so one gap
  // cannot throw the filter.
  if (dt > 0.05f) dt = 0.05f;

  int16_t rax, ray, raz, rgx, rgy, rgz;
  if (!mpuReadMotion(&rax, &ray, &raz, &rgx, &rgy, &rgz)) {
    if (++imuFailCount > 20) {                // bus glitch or brownout
      imuFailCount = 0;
      if (mpuInit()) {
        sendStatus("status", "imu_reinitialized");
      } else {
        imuAvailable = false;
        sendStatus("error", "imu_lost");
      }
    }
    return;
  }
  imuFailCount = 0;

  float gx = ((float)rgx - gyroBiasX) / GYRO_LSB_PER_DPS * (float)DEG_TO_RAD;
  float gy = ((float)rgy - gyroBiasY) / GYRO_LSB_PER_DPS * (float)DEG_TO_RAD;
  float gz = ((float)rgz - gyroBiasZ) / GYRO_LSB_PER_DPS * (float)DEG_TO_RAD;

  float ax = (float)rax / ACCEL_LSB_PER_G;
  float ay = (float)ray / ACCEL_LSB_PER_G;
  float az = (float)raz / ACCEL_LSB_PER_G;

  remapAxes(gx, gy, gz);
  remapAxes(ax, ay, az);

  madgwickUpdate(gx, gy, gz, ax, ay, az, dt);
}

// Returns the orientation to transmit, applying the tare if one is set.
void getOutputQuat(float &w, float &x, float &y, float &z) {
  if (!tareActive) {
    w = quatW;
    x = quatX;
    y = quatY;
    z = quatZ;
    return;
  }
  // conj(tare) * raw
  float aw = tareW, ax = -tareX, ay = -tareY, az = -tareZ;
  float bw = quatW, bx = quatX, by = quatY, bz = quatZ;
  w = aw * bw - ax * bx - ay * by - az * bz;
  x = aw * bx + ax * bw + ay * bz - az * by;
  y = aw * by - ax * bz + ay * bw + az * bx;
  z = aw * bz + ax * by - ay * bx + az * bw;
}

// ---------------------------------------------------------------------------
// Sensor configuration
// ---------------------------------------------------------------------------

uint8_t maxFrequencyFor(uint8_t res) {
  return (res == 4) ? 60 : 15;
}

// Applies resolution + frequency. Ranging must be stopped while reconfiguring.
bool applySensorConfig(uint8_t res, uint8_t hz) {
  if (!sensorAvailable) return false;

  uint8_t maxHz = maxFrequencyFor(res);
  if (hz < 1) hz = 1;
  if (hz > maxHz) hz = maxHz;

  sensor.stopRanging();
  delay(10);

  // On failure, restart ranging with whatever the sensor still holds so the
  // stream never dies silently.
  if (!sensor.setResolution(res * res)) { sensor.startRanging(); return false; }
  if (!sensor.setRangingFrequency(hz)) { sensor.startRanging(); return false; }

  resolution = res;
  rangingHz = hz;

  sensor.startRanging();
  return true;
}

// ---------------------------------------------------------------------------
// Command handling
// ---------------------------------------------------------------------------

void dumpRawIMU() {
  int16_t ax, ay, az, gx, gy, gz;
  if (!imuAvailable || !mpuReadMotion(&ax, &ay, &az, &gx, &gy, &gz)) {
    sendStatus("error", "imu_read_failed");
    return;
  }
  char line[96];
  char *p = line;
  p = appendStr(p, "a ");
  p = appendInt(p, ax); *p++ = ' ';
  p = appendInt(p, ay); *p++ = ' ';
  p = appendInt(p, az);
  p = appendStr(p, "  g ");
  p = appendInt(p, gx); *p++ = ' ';
  p = appendInt(p, gy); *p++ = ' ';
  p = appendInt(p, gz);
  *p = '\0';
  sendStatus("status", line);
}

void handleCommand(const char *cmd, uint8_t len) {
  if (len == 0) return;

  switch (cmd[0]) {
    case '?':
      sendIdentify();
      break;

    case 's':
      streaming = (len > 1 && cmd[1] == '0') ? false : true;
      sendStatus("status", streaming ? "streaming" : "paused");
      break;

    case 'r': {
      uint8_t res = (len > 1 && cmd[1] == '4') ? 4 : 8;
      if (applySensorConfig(res, rangingHz)) {
        sendIdentify();
      } else {
        sendStatus("error", "reconfigure_failed");
      }
      break;
    }

    case 'f': {
      int hz = atoi(cmd + 1);
      if (hz <= 0) {
        sendStatus("error", "bad_frequency");
        break;
      }
      if (applySensorConfig(resolution, (uint8_t)hz)) {
        sendIdentify();
      } else {
        sendStatus("error", "reconfigure_failed");
      }
      break;
    }

    case 't':  // Tare: remember the current orientation as the new zero
      tareW = quatW;
      tareX = quatX;
      tareY = quatY;
      tareZ = quatZ;
      tareActive = true;
      sendStatus("status", "tared");
      break;

    case 'T':
      tareActive = false;
      sendStatus("status", "tare_cleared");
      break;

    case 'x':
      sendReflectance = (len > 1 && cmd[1] == '1');
      sendStatus("status", sendReflectance ? "reflectance_on" : "reflectance_off");
      break;

    case 'c':
      if (!imuAvailable) { sendStatus("error", "no_imu"); break; }
      sendStatus("status", "calibrating_hold_still");
      if (calibrateGyro()) {
        sendStatus("status", "gyro_calibrated");
      } else {
        sendStatus("error", "calibration_failed_board_moved");
      }
      lastImuMicros = micros();
      break;

    case 'd':
      dumpRawIMU();
      break;

    case 'R':
      sendStatus("status", "rebooting");
      Serial.flush();
      delay(50);
      ESP.restart();
      break;

    default:
      sendStatus("error", "unknown_command");
      break;
  }
}

void pollCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf, cmdLen);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ---------------------------------------------------------------------------
// Frame output
// ---------------------------------------------------------------------------

void sendFrame() {
  const uint16_t zones = (uint16_t)resolution * resolution;
  char *p = txBuf;

  p = appendStr(p, "{\"v\":\"" FW_VERSION "\",\"seq\":");
  p = appendInt(p, (int32_t)frameSeq++);
  p = appendStr(p, ",\"t\":");
  p = appendInt(p, (int32_t)millis());
  p = appendStr(p, ",\"res\":");
  p = appendInt(p, resolution);
  p = appendStr(p, ",\"hz\":");
  p = appendInt(p, rangingHz);

  p = appendStr(p, ",\"distances\":[");
  for (uint16_t i = 0; i < zones; i++) {
    if (i) *p++ = ',';
    p = appendInt(p, measurementData.distance_mm[i]);
  }

  p = appendStr(p, "],\"status\":[");
  for (uint16_t i = 0; i < zones; i++) {
    if (i) *p++ = ',';
    p = appendInt(p, measurementData.target_status[i]);
  }
  *p++ = ']';

#ifndef VL53L5CX_DISABLE_REFLECTANCE
  if (sendReflectance) {
    p = appendStr(p, ",\"refl\":[");
    for (uint16_t i = 0; i < zones; i++) {
      if (i) *p++ = ',';
      p = appendInt(p, measurementData.reflectance[i]);
    }
    *p++ = ']';
  }
#endif

  if (imuAvailable) {
    float w, x, y, z;
    getOutputQuat(w, x, y, z);
    p = appendStr(p, ",\"quat\":[");
    p = appendFixed6(p, w);
    *p++ = ',';
    p = appendFixed6(p, x);
    *p++ = ',';
    p = appendFixed6(p, y);
    *p++ = ',';
    p = appendFixed6(p, z);
    *p++ = ']';
  }

  *p++ = '}';
  *p++ = '\n';

  Serial.write((uint8_t *)txBuf, p - txBuf);
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);

  sendStatus("status", "initializing");

  // --- bus 0: ToF sensor -----------------------------------------------
  // Enable I2C on the ToF sensor by driving LPn HIGH
  pinMode(LPN_PIN, OUTPUT);
  digitalWrite(LPN_PIN, HIGH);
  delay(10);

  Wire.begin(SDA_TOF, SCL_TOF, I2C_SPEED_TOF);
  sendStatus("status", "i2c0_ready_tof");

  // --- bus 1: IMU -------------------------------------------------------
  Wire1.begin(SDA_IMU, SCL_IMU, I2C_SPEED_IMU);
  sendStatus("status", "i2c1_ready_imu");

  // ToF sensor. On failure we keep running so the viewer can report why.
  // If your library version lacks this overload, plain sensor.begin() also
  // works — Wire is already bound to SDA_TOF / SCL_TOF above.
  if (sensor.begin(TOF_ADDR, Wire)) {
    sensorAvailable = true;
    sendStatus("status", "sensor_found");
    sensor.setResolution(resolution * resolution);
    sensor.setRangingFrequency(rangingHz);
    sensor.startRanging();
    sendStatus("status", "ranging_started");
  } else {
    sendStatus("error", "sensor_init_failed");
  }

  // MPU6050 on its own bus.
  if (mpuInit()) {
    imuAvailable = true;
    sendStatus("status", "imu_found");

    sendStatus("status", "calibrating_hold_still");
    if (calibrateGyro()) {
      sendStatus("status", "gyro_calibrated");
    } else {
      // Keep going with zero bias rather than refusing to start. Yaw will
      // creep until the user sends 'c' with the board held still.
      sendStatus("error", "calibration_failed_board_moved");
    }

    seedOrientationFromGravity();
    lastImuMicros = micros();
    sendStatus("status", "imu_ready");
  } else {
    sendStatus("status", "imu_not_found");
  }

  sendIdentify();
}

void loop() {
  pollCommands();
  readIMU();

  if (!sensorAvailable) {
    // Report periodically instead of blocking forever
    if (millis() - lastErrorReport > 2000) {
      lastErrorReport = millis();
      sendStatus("error", "sensor_unavailable");
    }
    delay(5);
    return;
  }

  if (streaming && sensor.isDataReady()) {
    if (sensor.getRangingData(&measurementData)) {
      sendFrame();
    }
  }

  // Short enough that the 200 Hz IMU schedule is never the bottleneck.
  delay(1);
}
