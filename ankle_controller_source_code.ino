/*
 * Event-triggered prosthetic ankle controller (ESP32)
 *
 * Contraction is started by an FSR under the foot, the return is started by toe
 * clearance (VL53L0X), and the foot-shank angle from two MPU-6050 IMUs is used as
 * PI feedback (position trim) while holding and after returning home.
 *
 * Driver SLP/RST (GPIO32) is controlled only by the serial commands wake / sleep.
 * Serial monitor: 115200 baud, newline line ending.
 *
 * Calibration order:
 *   zero, axis, open, wake, load, load, j, extended|contracted <mm>,
 *   test, yes|wrong, target <deg>, save, arm
 *
 * Other commands: off, sleep, home, status, plot, quiet, forget, s <pps>, a <pps2>
 *
 * Pins: STEP 26, DIR 27, SLP/RST 32, FSR 34, FLT 4, toe XSHUT 25, heel XSHUT 33,
 *       I2C SDA 21 / SCL 22 (IMUs 0x68 foot, 0x69 shank; ToF 0x30 toe, 0x31 heel)
 */
#include <Arduino.h>
#include <Wire.h>
#include <AccelStepper.h>
#include <Adafruit_VL53L0X.h>
#include <Preferences.h>
#include <math.h>

constexpr int STEP_PIN = 26, DIR_PIN = 27, WAKE_PIN = 32;   // WAKE_PIN = driver SLP/RST
constexpr int FSR_PIN = 34, TOE_XSHUT = 25, HEEL_XSHUT = 33;
constexpr int FLT_PIN = 4;   // driver FLT (open drain, active low). Unconnected is harmless.
constexpr uint8_t IMU_ADDR[] = {0x68, 0x69};  // Foot, shank

constexpr float HOME_ANGLE = 90.0f;
constexpr float STROKE_MM = 20.0f;
constexpr float TRIM_MM = 2.0f;
constexpr float KP_MM_PER_DEG = 0.15f;
constexpr float KI_MM_PER_DEG_S = 0.05f;
constexpr float DEADBAND_DEG = 1.0f;
constexpr float ANKLE_MIN_DEG = 60.0f;    // hard safety window: SET TO YOUR MECHANISM
constexpr float ANKLE_MAX_DEG = 120.0f;
constexpr float FSR_PRESS = 55.0f, FSR_RELEASE = 45.0f;
constexpr uint32_t PRESS_CONFIRM_MS = 10, RELEASE_CONFIRM_MS = 40;
constexpr int TOE_RETURN_MM = 50;
constexpr float RETURN_SPEED_SCALE = 0.5f;   // fraction of speed during return
constexpr float RETURN_ACCEL_SCALE = 0.4f;   // fraction of accel during return
constexpr uint32_t SAVE_VERSION = 1;         // bump if the saved struct changes

AccelStepper motor(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
Adafruit_VL53L0X toe, heel;
Preferences prefs;

struct Vec { float x, y, z; };
struct Imu { Vec accel, gyro; };
struct Range {
  int mm, error, status;
  uint32_t time, id;
  bool valid;
};
struct Frame {
  Imu imu[2];
  Range toe, heel;
  uint32_t time, id;
  bool valid;
};
struct Mount { Vec gravity, axis, bias; };

struct Saved {
  uint32_t version;
  Mount mount[2];
  float openingSign, signedStepsPerMM, responseSign, contractAngle;
  int fsrFree, fsrLoaded;
  bool targetOK;
};

Frame published = {}, sample = {};
Mount mount[2] = {};
portMUX_TYPE sensorLock = portMUX_INITIALIZER_UNLOCKED;

enum State {
  OFF, JOG, TEST, CAL_RETURN, WAIT_RELEASE, WAIT_LOAD,
  CONTRACT, HOLD, RETURN_HOME, HOME_TRIM
};

const char *const NAME[] = {
  "disarmed", "jog", "direction test", "calibration return",
  "waiting for release", "waiting for load", "contracting",
  "holding contracted", "returning home", "correcting home"
};

State state = OFF;
bool awake = false, zeroOK = false, axisOK = false, angleOK = false;
bool filterOK = false, loadPrepared = false, fsrOK = false;
bool directionOK = false, targetOK = false, plotting = false;
bool fsrTiming = false, faultSeen = false;

float tilt[2] = {}, ankle = HOME_ANGLE, openingSign = 1.0f;
float signedStepsPerMM = 0, responseSign = 0;
float testStartAngle = HOME_ANGLE, contractAngle = HOME_ANGLE;
float fsrPct = 0, correctionMM = 0, integralMM = 0;
long plannedSteps = 0;
int fsrFree = 0, fsrLoaded = 0, fsrMV = 0, toeHits = 0;
int speedLimit = 400, acceleration = 2000;
uint32_t angleID = 0, angleTime = 0, toeID = 0;
uint32_t fsrSince = 0, lastFSR = 0, lastPlot = 0, lastTrim = 0;

Vec add(Vec a, Vec b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
Vec mul(Vec a, float k) { return {a.x*k, a.y*k, a.z*k}; }
float dot(Vec a, Vec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
float norm(Vec a) { return sqrtf(dot(a, a)); }
Vec cross(Vec a, Vec b) {
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
float wrap(float a) { return remainderf(a, 360.0f); }

void setState(State next) {
  state = next;
  fsrTiming = false;
  integralMM = 0;
  lastTrim = millis();
  bool gentle = (next == RETURN_HOME || next == HOME_TRIM);
  motor.setMaxSpeed(gentle ? speedLimit * RETURN_SPEED_SCALE : speedLimit);
  motor.setAcceleration(gentle ? acceleration * RETURN_ACCEL_SCALE : acceleration);
  if (!plotting) Serial.println(NAME[state]);
}

// Cancels motion only. Never changes the driver SLP/RST pin.
void stopMotion(const char *why) {
  motor.setCurrentPosition(motor.currentPosition());
  correctionMM = 0;
  loadPrepared = false;
  plotting = false;
  setState(OFF);
  Serial.println(why);
}

// The ONLY place the SLP/RST pin changes after boot. Called only by serial commands.
void setDriver(bool on) {
  if (on == awake) return;
  digitalWrite(WAKE_PIN, on ? HIGH : LOW);
  if (on) delay(5);
  awake = on;
}

int readFSR() {
  long sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogReadMilliVolts(FSR_PIN);
  return sum / 8;
}

bool writeReg(uint8_t a, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t a, uint8_t reg, uint8_t *data, size_t n) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(a, n) != n) return false;
  for (size_t i = 0; i < n; ++i) data[i] = Wire.read();
  return true;
}

int16_t wordAt(const uint8_t *p) {
  return int16_t((uint16_t(p[0]) << 8) | p[1]);
}

bool startIMU(uint8_t a) {
  uint8_t who = 0;
  return readRegs(a, 0x75, &who, 1) && who == 0x68 &&
         writeReg(a, 0x6B, 1) && writeReg(a, 0x1A, 3) &&
         writeReg(a, 0x1B, 8) && writeReg(a, 0x1C, 0);
}

bool readIMU(uint8_t a, Imu &s) {
  uint8_t d[14];
  if (!readRegs(a, 0x3B, d, sizeof(d))) return false;
  s.accel = {wordAt(d)/16384.0f, wordAt(d+2)/16384.0f, wordAt(d+4)/16384.0f};
  s.gyro = {wordAt(d+8)/65.5f, wordAt(d+10)/65.5f, wordAt(d+12)/65.5f};
  return true;
}

Range readRange(Adafruit_VL53L0X &sensor, uint32_t id) {
  VL53L0X_RangingMeasurementData_t r = {};
  int error = sensor.rangingTest(&r);
  int status = error == 0 ? int(r.RangeStatus) : -1;
  bool valid = status == 0;
  return {valid ? int(r.RangeMilliMeter) : -1, error, status, millis(), id, valid};
}

void publish(const Frame &f) {
  portENTER_CRITICAL(&sensorLock);
  published = f;
  portEXIT_CRITICAL(&sensorLock);
}

void copyFrame() {
  portENTER_CRITICAL(&sensorLock);
  sample = published;
  portEXIT_CRITICAL(&sensorLock);
}

void sensorTask(void *) {
  Frame f = {};
  bool readToe = true;

  for (;;) {
    bool foot = readIMU(IMU_ADDR[0], f.imu[0]);
    bool shank = readIMU(IMU_ADDR[1], f.imu[1]);
    f.valid = foot && shank;
    f.time = millis();
    ++f.id;
    publish(f);

    if (readToe) f.toe = readRange(toe, f.toe.id + 1);
    else f.heel = readRange(heel, f.heel.id + 1);
    publish(f);
    readToe = !readToe;
    vTaskDelay(1);
  }
}

bool freshRange(const Range &r) {
  return r.valid && r.id && millis() - r.time <= 350;
}

bool projectedTilt(int i, Vec gravity, float &out) {
  const Mount &m = mount[i];
  Vec ref = add(m.gravity, mul(m.axis, -dot(m.axis, m.gravity)));
  Vec now = add(gravity, mul(m.axis, -dot(m.axis, gravity)));
  if (norm(ref) < 0.25f || norm(now) < 0.25f) return false;
  out = atan2f(dot(m.axis, cross(now, ref)), dot(now, ref)) * RAD_TO_DEG;
  return isfinite(out);
}

void updateAngle() {
  if (!angleOK || sample.id == angleID) return;
  angleID = sample.id;
  float measured[2];

  if (!sample.valid ||
      !projectedTilt(0, sample.imu[0].accel, measured[0]) ||
      !projectedTilt(1, sample.imu[1].accel, measured[1])) {
    filterOK = false;
    return;
  }

  float dt = (sample.time - angleTime) * 0.001f;
  angleTime = sample.time;

  for (int i = 0; i < 2; ++i) {
    if (!filterOK || dt > 0.15f) {
      tilt[i] = measured[i];
    } else {
      Vec gyro = add(sample.imu[i].gyro, mul(mount[i].bias, -1));
      float prediction = wrap(tilt[i] + dot(gyro, mount[i].axis) * dt);
      tilt[i] = wrap(prediction + dt / (0.35f + dt) * wrap(measured[i] - prediction));
    }
  }

  ankle = HOME_ANGLE + openingSign * wrap(tilt[0] - tilt[1]);
  filterOK = true;
}

bool feedbackOK() {
  return angleOK && filterOK && sample.valid && millis() - angleTime <= 150;
}

bool capturePose(Imu pose[2]) {
  pose[0] = {};
  pose[1] = {};
  copyFrame();
  uint32_t seen = sample.id, start = millis();
  constexpr int N = 20;

  for (int n = 0; n < N;) {
    if (millis() - start > 6000) return false;
    delay(2);
    copyFrame();
    if (sample.id == seen) continue;
    seen = sample.id;
    if (!sample.valid) continue;

    for (int i = 0; i < 2; ++i) {
      if (norm(sample.imu[i].gyro) > 10.0f) return false;
      pose[i].accel = add(pose[i].accel, mul(sample.imu[i].accel, 1.0f/N));
      pose[i].gyro = add(pose[i].gyro, mul(sample.imu[i].gyro, 1.0f/N));
    }
    ++n;
  }
  return true;
}

int averageFSR() {
  long sum = 0;
  for (int i = 0; i < 50; ++i) {
    sum += readFSR();
    delay(10);
  }
  return sum / 50;
}

bool fsrConfirmed(bool condition, uint32_t ms) {
  if (!condition) {
    fsrTiming = false;
    return false;
  }
  if (!fsrTiming) {
    fsrTiming = true;
    fsrSince = millis();
  }
  return millis() - fsrSince >= ms;
}

void moveMM(float mm) {
  plannedSteps = lroundf(mm * signedStepsPerMM);
  if (plannedSteps != motor.targetPosition()) motor.moveTo(plannedSteps);
}

// PI trim around a nominal position, with deadband and anti-windup.
void trimPosition(float nominalMM, float desiredAngle) {
  uint32_t now = millis();
  float dt = constrain((now - lastTrim) * 0.001f, 0.0f, 0.05f);
  lastTrim = now;

  float error = desiredAngle - ankle;
  float excess = copysignf(fmaxf(fabsf(error) - DEADBAND_DEG, 0.0f), error);

  float p = KP_MM_PER_DEG * excess;
  integralMM += KI_MM_PER_DEG_S * excess * dt;

  float room = fmaxf(TRIM_MM - fabsf(p), 0.0f);
  integralMM = constrain(integralMM, -room, room);

  float trim = constrain(responseSign * (p + integralMM), -TRIM_MM, TRIM_MM);
  float corrected = constrain(nominalMM + trim, 0.0f, STROKE_MM);

  correctionMM = corrected - nominalMM;
  moveMM(corrected);
}

void control() {
  bool active = state == CONTRACT || state == HOLD ||
                state == RETURN_HOME || state == HOME_TRIM;
  if (active && !feedbackOK()) {
    stopMotion("IMU feedback lost. Steps stopped.");
    return;
  }
  if (active && (ankle < ANKLE_MIN_DEG || ankle > ANKLE_MAX_DEG)) {
    stopMotion("Ankle angle outside safe window. Steps stopped.");
    return;
  }

  switch (state) {
    case WAIT_RELEASE:
      if (fsrConfirmed(fsrOK && fsrPct <= FSR_RELEASE, RELEASE_CONFIRM_MS)) setState(WAIT_LOAD);
      break;

    case WAIT_LOAD:
      if (!fsrConfirmed(fsrOK && fsrPct >= FSR_PRESS, PRESS_CONFIRM_MS)) break;
      if (!awake || !directionOK || !targetOK || !feedbackOK()) {
        Serial.println("Still armed. Send wake / finish calibration / restore IMU feedback, then release and retry.");
        setState(WAIT_RELEASE);
        break;
      }
      correctionMM = 0;
      moveMM(STROKE_MM);
      setState(CONTRACT);
      break;

    case CONTRACT:
      if (motor.distanceToGo() == 0) {
        toeID = sample.toe.id;
        toeHits = 0;
        setState(HOLD);
      }
      break;

    case HOLD:
      if (sample.toe.id != toeID) {
        toeID = sample.toe.id;
        toeHits = freshRange(sample.toe) && sample.toe.mm >= TOE_RETURN_MM
                ? toeHits + 1 : 0;
        if (toeHits >= 2) {
          correctionMM = 0;
          moveMM(0);
          setState(RETURN_HOME);
          break;
        }
      }
      trimPosition(STROKE_MM, contractAngle);
      break;

    case RETURN_HOME:
      if (motor.distanceToGo() == 0) setState(HOME_TRIM);
      break;

    case HOME_TRIM:
      trimPosition(0, HOME_ANGLE);
      if (fsrConfirmed(fsrOK && fsrPct <= FSR_RELEASE, RELEASE_CONFIRM_MS)) setState(WAIT_LOAD);
      break;

    case CAL_RETURN:
      if (motor.distanceToGo() == 0) setState(OFF);
      break;

    default:
      break;
  }
}

bool saveCal() {
  Saved s = {};
  s.version = SAVE_VERSION;
  s.mount[0] = mount[0];
  s.mount[1] = mount[1];
  s.openingSign = openingSign;
  s.signedStepsPerMM = signedStepsPerMM;
  s.responseSign = responseSign;
  s.contractAngle = contractAngle;
  s.fsrFree = fsrFree;
  s.fsrLoaded = fsrLoaded;
  s.targetOK = targetOK;
  if (!prefs.begin("ankle", false)) return false;
  size_t n = prefs.putBytes("cal", &s, sizeof(s));
  prefs.end();
  return n == sizeof(s);
}

bool loadCal() {
  Saved s;
  if (!prefs.begin("ankle", true)) return false;
  bool ok = prefs.getBytesLength("cal") == sizeof(s) &&
            prefs.getBytes("cal", &s, sizeof(s)) == sizeof(s);
  prefs.end();
  if (!ok || s.version != SAVE_VERSION) return false;
  if (!isfinite(s.signedStepsPerMM) || s.signedStepsPerMM == 0 ||
      s.responseSign == 0 || abs(s.fsrLoaded - s.fsrFree) < 100) return false;

  mount[0] = s.mount[0];
  mount[1] = s.mount[1];
  openingSign = s.openingSign;
  signedStepsPerMM = s.signedStepsPerMM;
  responseSign = s.responseSign;
  contractAngle = s.contractAngle;
  fsrFree = s.fsrFree;
  fsrLoaded = s.fsrLoaded;
  targetOK = s.targetOK;
  zeroOK = axisOK = angleOK = fsrOK = directionOK = true;
  filterOK = false;
  angleID = 0;
  return true;
}

void forgetCal() {
  prefs.begin("ankle", false);
  prefs.clear();
  prefs.end();
}

bool valueAfter(const String &line, const char *prefix, float &v) {
  if (!line.startsWith(prefix)) return false;
  const char *start = line.c_str() + strlen(prefix);
  char *end;
  v = strtof(start, &end);
  return end != start && *end == '\0' && isfinite(v);
}

void printRange(const char *name, const Range &r) {
  Serial.printf("%s=%d mm error=%d RangeStatus=%d age=%lu ms\n", name,
                freshRange(r) ? r.mm : -1, r.error, r.status,
                (unsigned long)(millis() - r.time));
}

void command(String line) {
  line.trim();
  line.toLowerCase();
  if (!line.length()) return;

  bool still = motor.distanceToGo() == 0;
  bool idle = state == OFF && still;
  bool calHome = idle && motor.currentPosition() == 0;
  float v;

  if (line == "off") {
    stopMotion("Motion cancelled. Driver retains its current power state.");
  } else if (line == "wake") {
    if (awake) {
      Serial.println("Driver already awake.");
    } else {
      setDriver(true);
      Serial.println("Driver AWAKE (SLP/RST HIGH). Motor is holding.");
    }
  } else if (line == "sleep") {
    if (state != OFF || !still) stopMotion("Motion cancelled before sleep.");
    setDriver(false);
    Serial.println("Driver ASLEEP (SLP/RST LOW). Motor is free to backdrive. "
                   "If the actuator moved, put it at home and send home.");
  } else if (line == "home" && state == OFF && still) {
    motor.setCurrentPosition(0);
    correctionMM = 0;
    Serial.println("Position counter set to 0. Make sure the actuator is physically at home.");
  } else if (line == "status") {
    Serial.printf("%s Driver=%s Angle=%.1f IMU_OK=%d FSR=%d mV (%.1f%%) "
                  "Pos=%ld Target=%ld Trim=%.2f mm Int=%.2f mm Speed=%d Accel=%d\n",
                  NAME[state], awake ? "AWAKE" : "SLEEP", ankle, feedbackOK(),
                  fsrMV, fsrPct, motor.currentPosition(), motor.targetPosition(),
                  correctionMM, integralMM, speedLimit, acceleration);
    printRange("Toe", sample.toe);
    printRange("Heel", sample.heel);
  } else if (line == "plot") {
    plotting = true;
  } else if (line == "quiet") {
    plotting = false;
  } else if (valueAfter(line, "s ", v) && v >= 1 && v <= 10000) {
    speedLimit = lroundf(v);
    motor.setMaxSpeed(speedLimit);
    Serial.printf("Speed %d pulses/s\n", speedLimit);
  } else if (valueAfter(line, "a ", v) && v >= 1 && v <= 100000) {
    acceleration = lroundf(v);
    motor.setAcceleration(acceleration);
    Serial.printf("Acceleration %d pulses/s^2\n", acceleration);
  } else if (line == "zero" && calHome) {
    zeroOK = axisOK = angleOK = filterOK = false;
    fsrOK = loadPrepared = directionOK = targetOK = false;
    signedStepsPerMM = responseSign = 0;
    Imu p[2];
    if (!capturePose(p)) {
      Serial.println("Hold both IMUs still, then retry zero.");
      return;
    }
    for (int i = 0; i < 2; ++i) {
      mount[i].gravity = p[i].accel;
      mount[i].bias = p[i].gyro;
    }
    fsrFree = averageFSR();
    zeroOK = true;
    Serial.printf("Zero saved. Unloaded FSR=%d mV. Tilt whole fixture and send axis.\n", fsrFree);
  } else if (line == "axis" && calHome && zeroOK) {
    axisOK = angleOK = filterOK = false;
    Imu p[2];
    if (!capturePose(p)) {
      Serial.println("Hold the tilted fixture still, then retry axis.");
      return;
    }
    float rotation[2];
    for (int i = 0; i < 2; ++i) {
      Vec axis = cross(p[i].accel, mount[i].gravity);
      float length = norm(axis);
      rotation[i] = atan2f(length, dot(p[i].accel, mount[i].gravity)) * RAD_TO_DEG;
      if (length < 0.1f || rotation[i] < 15 || rotation[i] > 55) {
        Serial.println("Tilt the whole fixture 25-35 degrees and retry axis.");
        return;
      }
      mount[i].axis = mul(axis, 1.0f/length);
    }
    if (fabsf(rotation[0] - rotation[1]) > 5) {
      Serial.println("Hold the ankle fixed while tilting both IMUs and retry axis.");
      return;
    }
    axisOK = true;
    Serial.println("Open the ankle about 10-15 degrees and send open.");
  } else if (line == "open" && calHome && axisOK) {
    angleOK = filterOK = false;
    Imu p[2];
    float foot, shank;
    if (!capturePose(p) || !projectedTilt(0, p[0].accel, foot) ||
        !projectedTilt(1, p[1].accel, shank)) {
      Serial.println("Hold the open pose still and retry open.");
      return;
    }
    float delta = wrap(foot - shank);
    if (fabsf(delta) < 6 || fabsf(delta) > 25) {
      Serial.println("Open about 10-15 degrees from neutral and retry open.");
      return;
    }
    openingSign = delta > 0 ? 1.0f : -1.0f;
    angleID = 0;
    angleOK = true;
    Serial.println("Return to marked physical home. Send wake to engage holding torque, then load.");
  } else if (line == "load" && calHome && angleOK) {
    if (!loadPrepared) {
      fsrOK = false;
      loadPrepared = true;
      Serial.printf("Driver is %s. Apply pressure, then send load again.\n",
                    awake ? "AWAKE" : "ASLEEP");
      return;
    }
    fsrLoaded = averageFSR();
    fsrOK = abs(fsrLoaded - fsrFree) >= 100;
    Serial.printf("Unloaded=%d mV Loaded=%d mV. %s\n", fsrFree, fsrLoaded,
                  fsrOK ? "Release FSR and send j." : "Span too small. Retry load.");
    if (fsrOK) loadPrepared = false;
  } else if (line == "j") {
    if (!calHome) {
      Serial.println("j rejected: motor must be idle at position 0. Send off, then status.");
    } else if (!awake) {
      Serial.println("j rejected: driver asleep. Send wake first.");
    } else if (!fsrOK) {
      Serial.println("j rejected: FSR not calibrated. Send load twice.");
    } else if (fsrPct > FSR_RELEASE) {
      Serial.printf("j rejected: FSR reads %.1f%% (needs <= %.0f%%). Release it fully or redo zero/load.\n",
                    fsrPct, FSR_RELEASE);
    } else {
      directionOK = false;
      signedStepsPerMM = 0;
      motor.moveTo(100);
      setState(JOG);
      Serial.println("Measure travel. Send extended <mm> or contracted <mm>.");
    }
  } else if (state == JOG && still &&
             (valueAfter(line, "extended ", v) || valueAfter(line, "contracted ", v)) &&
             v >= 0.1f && v <= 70.0f) {
    signedStepsPerMM = (line.startsWith("extended ") ? -100.0f : 100.0f) / v;
    motor.moveTo(0);
    setState(CAL_RETURN);
    Serial.println("After return, send test.");
  } else if (line == "test" && calHome && awake && feedbackOK() && signedStepsPerMM != 0) {
    directionOK = false;
    testStartAngle = ankle;
    moveMM(2.0f);
    setState(TEST);
    Serial.println("After it stops and settles, send yes if it contracted or wrong if it extended.");
  } else if ((line == "yes" || line == "wrong") && state == TEST && still) {
    if (line == "wrong") {
      signedStepsPerMM = -signedStepsPerMM;
      Serial.println("Direction flipped. Repeat test after return.");
    } else {
      float delta = ankle - testStartAngle;
      directionOK = feedbackOK() && fabsf(delta) >= 0.5f;
      if (directionOK) {
        responseSign = delta > 0 ? 1.0f : -1.0f;
        Serial.printf("Contraction confirmed. Measured angle change %+.1f degrees.\n", delta);
      } else {
        Serial.println("Angle change too small to establish feedback direction. Check linkage and IMUs.");
      }
    }
    moveMM(0);
    setState(CAL_RETURN);
  } else if (valueAfter(line, "target ", v) && idle && directionOK) {
    if ((v - HOME_ANGLE) * responseSign <= 0 || fabsf(v - HOME_ANGLE) > 90) {
      Serial.println("Choose a contracted target in the direction measured by test.");
      return;
    }
    if (v < ANKLE_MIN_DEG || v > ANKLE_MAX_DEG) {
      Serial.println("Target is outside the safe angle window (ANKLE_MIN_DEG..ANKLE_MAX_DEG).");
      return;
    }
    contractAngle = v;
    targetOK = true;
    Serial.printf("Contracted angle target %.1f degrees.\n", contractAngle);
  } else if (line == "arm" && idle && !awake) {
    Serial.println("arm rejected: driver is asleep. Send wake first.");
  } else if (line == "arm" && idle) {
    setState(WAIT_RELEASE);
    Serial.println("Armed. Release the FSR, then press it.");
  } else if (line == "save" && idle && directionOK && fsrOK && angleOK) {
    Serial.println(saveCal() ? "Calibration saved to flash." : "Save failed.");
  } else if (line == "forget" && idle) {
    forgetCal();
    Serial.println("Saved calibration erased. Reboot and recalibrate.");
  } else {
    Serial.println("Commands: zero, axis, open, wake, sleep, home, load, j, extended/contracted, "
                   "test, yes/wrong, target <deg>, arm, off, save, forget, status, plot, quiet, "
                   "s <pps>, a <pps2>.");
  }
}

bool responds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void startupFault(const char *why) {
  for (;;) {
    Serial.println(why);
    delay(1500);
  }
}

void setup() {
  digitalWrite(WAKE_PIN, LOW);      // driver starts asleep; only serial commands change it
  pinMode(WAKE_PIN, OUTPUT);
  pinMode(FSR_PIN, INPUT);
  pinMode(FLT_PIN, INPUT_PULLUP);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());

  motor.setMinPulseWidth(3);
  motor.setMaxSpeed(speedLimit);
  motor.setAcceleration(acceleration);
  pinMode(TOE_XSHUT, OUTPUT_OPEN_DRAIN);
  pinMode(HEEL_XSHUT, OUTPUT_OPEN_DRAIN);
  digitalWrite(TOE_XSHUT, LOW);
  digitalWrite(HEEL_XSHUT, LOW);
  delay(30);
  Wire.begin(21, 22);
  Wire.setTimeOut(25);
  if (responds(0x29)) startupFault("Check XSHUT: 0x29 active with both sensors asleep.");

  pinMode(TOE_XSHUT, INPUT);
  delay(30);
  if (!toe.begin(0x30, false, &Wire)) startupFault("Toe startup failed.");
  pinMode(HEEL_XSHUT, INPUT);
  delay(30);
  if (!heel.begin(0x31, false, &Wire) || !responds(0x30) ||
      !responds(0x31) || responds(0x29)) startupFault("Check ToF address assignment.");

  if (!startIMU(0x68) || !startIMU(0x69)) startupFault("Check foot and shank IMUs.");
  if (xTaskCreatePinnedToCore(sensorTask, "sensors", 6144, nullptr, 1,
                              nullptr, 0) != pdPASS) startupFault("Sensor task failed.");
  if (loadCal()) {
    Serial.println("Saved calibration restored. Driver is ASLEEP. Put fixture at marked home, "
                   "check Angle with status, then send wake and arm.");
  } else {
    Serial.println("Driver asleep. Place fixture at marked home with FSR unloaded and send zero.");
  }
}

void loop() {
  copyFrame();
  updateAngle();

  if (millis() - lastFSR >= 5) {
    lastFSR = millis();
    fsrMV = readFSR();
    fsrPct = fsrOK ? constrain(100.0f * (fsrMV - fsrFree) /
                              (fsrLoaded - fsrFree), 0.0f, 100.0f) : 0;
  }

  static String input;
  if (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (input.length()) command(input);
      input = "";
    } else if (input.length() < 64) {
      input += ch;
    }
  }

  // Fault is only reported. It never changes the SLP/RST pin.
  if (awake && digitalRead(FLT_PIN) == LOW) {
    if (!faultSeen) {
      faultSeen = true;
      Serial.printf("DRIVER FAULT in state '%s', FSR=%.1f%%, Pos=%ld. "
                    "Position may be lost: return to home and send home.\n",
                    NAME[state], fsrPct, motor.currentPosition());
      stopMotion("Steps stopped because of driver fault.");
    }
  } else {
    faultSeen = false;
  }

  control();
  if (awake) motor.run();

  if (plotting && millis() - lastPlot >= 100) {
    lastPlot = millis();
    const float desired = state == CONTRACT || state == HOLD ? contractAngle : HOME_ANGLE;
    char row[260];
    int n = snprintf(row, sizeof(row),
        "Ankle_deg:%.1f\tTarget_deg:%.1f\tFSR_pct:%.1f\tToe_mm:%d\tHeel_mm:%d\t"
        "Trim_mm:%.2f\tInt_mm:%.2f\tMotorEst_mm:%.2f\n",
        ankle, desired, fsrPct, freshRange(sample.toe) ? sample.toe.mm : -1,
        freshRange(sample.heel) ? sample.heel.mm : -1, correctionMM, integralMM,
        signedStepsPerMM != 0 ? motor.currentPosition()/signedStepsPerMM : 0.0f);
    if (n > 0 && n < int(sizeof(row)) && Serial.availableForWrite() >= n) {
      Serial.write(reinterpret_cast<const uint8_t *>(row), n);
    }
  }

  if (motor.distanceToGo() == 0) delay(1);
}
