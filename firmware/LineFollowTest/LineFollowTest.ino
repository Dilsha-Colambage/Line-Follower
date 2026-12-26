// RoboPath - LINE FOLLOWING TEST ONLY (no ToF, gripper or encoders)
// ESP32-S3 DevKitC-1, 7x analog IR, TB6612FNG, SSD1306 OLED (live IR bars).
// Library needed: "Adafruit SSD1306" (installs Adafruit GFX and BusIO too).
//
// Tuner:  Wi-Fi "RoboPath-Tuner" / 12345678  ->  http://192.168.4.1
// Button: press = start (after 1 s) / stop.  Hold during reset = Wi-Fi OFF.
//
// Core 1: sensors + PID + motors (200 Hz).   Core 0: Wi-Fi + web page + OLED.

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include "web_page.h"

// ---------------------------------------------------------------- pins
const uint8_t IR_PIN[7] = {1, 2, 4, 5, 6, 7, 8};
const uint8_t PWMA = 38, AIN1 = 39, AIN2 = 45;  // left
const uint8_t PWMB = 42, BIN1 = 40, BIN2 = 41;  // right
const uint8_t BTN = 10, RGB_PIN = 48;
const uint8_t I2C_SDA = 11, I2C_SCL = 12, OLED_ADDR = 0x3C;

const char *AP_SSID = "RoboPath-Tuner";
const char *AP_PASS = "12345678";
const uint32_t PERIOD_MS = 5;   // control loop: 200 Hz
const uint32_t CAL_MS = 6000;
const uint32_t T_CHECK_MS = 60; // line must continue this long after a branch to be a T
const int MIN_CAL_RANGE = 250;  // ADC counts needed between white and black

// ---------------------------------------------------------------- tunable values
// Error is measured in "sensor spacings": -3 (line far left) .. +3 (far right).
float kp, ki, kd, dAlpha;
float baseSpd, maxSpd, minPwm, slow, turnSpd, lTrim, rTrim, invL, invR;
float emaA, overN, median, noiseF, lineThr, blackHi, irFlip;
float wideN, latchMs, lostMs, tBack, sqStop, sqMs;

struct Param {
  const char *key, *group, *label;
  float *v;
  float def, mn, mx, step;  // mn=0, mx=1, step=1 is shown as a switch
};

Param P[] = {
  {"kp",      "PID", "Kp",                                &kp,      28,   0,   150,  0.5},
  {"ki",      "PID", "Ki",                                &ki,      0,    0,   100,  0.5},
  {"kd",      "PID", "Kd",                                &kd,      1.5,  0,   20,   0.05},
  {"dAlpha",  "PID", "D filter (lower = smoother)",       &dAlpha,  0.35, 0.05, 1,   0.05},

  {"emaA",    "Sensor filter", "EMA alpha (lower = smoother)", &emaA, 0.5, 0.05, 1,  0.05},
  {"overN",   "Sensor filter", "Oversampling (reads)",    &overN,   4,    1,   8,    1},
  {"median",  "Sensor filter", "Median-of-3 spike filter", &median, 1,    0,   1,    1},
  {"noiseF",  "Sensor filter", "Ignore below (0-1000)",   &noiseF,  150,  0,   500,  10},
  {"lineThr", "Sensor filter", "Black threshold (0-1000)", &lineThr, 450, 100, 900,  10},
  {"blackHi", "Sensor filter", "Black gives higher ADC",  &blackHi, 1,    0,   1,    1},
  {"irFlip",  "Sensor filter", "IR1 is on the right",     &irFlip,  0,    0,   1,    1},

  {"baseSpd", "Motors", "Base speed",                     &baseSpd, 100,  0,   255,  1},
  {"maxSpd",  "Motors", "Max PWM",                        &maxSpd,  180,  0,   255,  1},
  {"minPwm",  "Motors", "Min PWM that moves",             &minPwm,  35,   0,   120,  1},
  {"slow",    "Motors", "Slow down on curves",            &slow,    0.4,  0,   0.9,  0.05},
  {"turnSpd", "Motors", "Corner pivot speed",             &turnSpd, 100,  0,   255,  1},
  {"lTrim",   "Motors", "Left trim",                      &lTrim,   1,    0.7, 1.3,  0.01},
  {"rTrim",   "Motors", "Right trim",                     &rTrim,   1,    0.7, 1.3,  0.01},
  {"invL",    "Motors", "Reverse left motor",             &invL,    0,    0,   1,    1},
  {"invR",    "Motors", "Reverse right motor",            &invR,    0,    0,   1,    1},

  {"wideN",   "Track", "Corner = this many black",        &wideN,   5,    4,   7,    1},
  {"latchMs", "Track", "Remember corner (ms)",            &latchMs, 400,  50,  1500, 10},
  {"lostMs",  "Track", "Stop if line lost (ms)",          &lostMs,  1800, 200, 5000, 50},
  {"tBack",   "Track", "After turning back, take side branch", &tBack, 1, 0, 1,  1},
  {"sqStop",  "Track", "Stop on black square",            &sqStop,  1,    0,   1,    1},
  {"sqMs",    "Track", "Black square time (ms)",          &sqMs,    300,  50,  1500, 10},
};
const int NP = sizeof(P) / sizeof(P[0]);
const char *NVS_NS = "linetest";  // separate from the main "robopath" namespace

// ---------------------------------------------------------------- shared state
enum State : uint8_t { IDLE, ARMED, RUN, SEARCH, CAL, MTEST };
const char *STATE_NAME[] = {"IDLE", "STARTING", "RUNNING", "SEARCHING", "CALIBRATING", "MOTOR TEST"};

volatile State state = IDLE;
const char *volatile msg = "Ready";
volatile bool reqStart = false, reqStop = false, reqCal = false;
volatile uint8_t reqTest = 0;  // 1 = left, 2 = right
volatile bool calOk = false;
volatile uint8_t badMask = 0;
volatile uint32_t workUs = 0;

// index 0 is always the robot's LEFT sensor
volatile int rawV[7], filtV[7], normV[7];
volatile float linePos = 0;
volatile int outL = 0, outR = 0;

int calMin[7], calMax[7];

// ---------------------------------------------------------------- storage
void loadAll() {
  for (int i = 0; i < NP; i++) *P[i].v = P[i].def;
  Preferences pr;
  if (!pr.begin(NVS_NS, false)) return;
  for (int i = 0; i < NP; i++) {
    float v = pr.getFloat(P[i].key, P[i].def);
    if (isfinite(v)) *P[i].v = constrain(v, P[i].mn, P[i].mx);
  }
  if (pr.getBytesLength("cMin") == sizeof(calMin) && pr.getBytesLength("cMax") == sizeof(calMax)) {
    pr.getBytes("cMin", calMin, sizeof(calMin));
    pr.getBytes("cMax", calMax, sizeof(calMax));
    calOk = true;
  }
  pr.end();
}

bool saveParams() {
  Preferences pr;
  if (!pr.begin(NVS_NS, false)) return false;
  bool ok = true;
  for (int i = 0; i < NP; i++) ok &= pr.putFloat(P[i].key, *P[i].v) == sizeof(float);
  pr.end();
  return ok;
}

bool saveCal() {
  Preferences pr;
  if (!pr.begin(NVS_NS, false)) return false;
  bool ok = pr.putBytes("cMin", calMin, sizeof(calMin)) == sizeof(calMin);
  ok &= pr.putBytes("cMax", calMax, sizeof(calMax)) == sizeof(calMax);
  pr.end();
  return ok;
}

// ---------------------------------------------------------------- motors
void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
#else
  ledcSetup(0, 20000, 8); ledcAttachPin(PWMA, 0);
  ledcSetup(1, 20000, 8); ledcAttachPin(PWMB, 1);
#endif
}

void pwmWrite(bool left, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(left ? PWMA : PWMB, duty);
#else
  ledcWrite(left ? 0 : 1, duty);
#endif
}

int driveOne(bool left, float v) {
  v *= left ? lTrim : rTrim;
  v = constrain(v, -maxSpd, maxSpd);
  float a = fabsf(v);
  if (a < minPwm * 0.5f) v = 0;                      // too small: stay still
  else if (a < minPwm) v = v > 0 ? minPwm : -minPwm;  // overcome stiction
  int cmd = lroundf(v);
  bool fwd = (cmd >= 0) != ((left ? invL : invR) > 0.5f);
  digitalWrite(left ? AIN1 : BIN1, cmd != 0 && fwd);
  digitalWrite(left ? AIN2 : BIN2, cmd != 0 && !fwd);
  pwmWrite(left, abs(cmd));
  return cmd;
}

void drive(float l, float r) {
  outL = driveOne(true, l);
  outR = driveOne(false, r);
}

void brake() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  pwmWrite(true, 255); pwmWrite(false, 255);
  outL = 0;
  outR = 0;
}

// ---------------------------------------------------------------- sensors + filters
// 1) oversample (min and max dropped when N >= 4)  2) median of 3  3) EMA low-pass
int hist[7][3];
float ema[7];
bool filtReady = false;

int median3(int a, int b, int c) {
  return max(min(a, b), min(max(a, b), c));
}

void readSensors() {
  static uint8_t h = 0;
  int n = constrain((int)lroundf(overN), 1, 8);
  int sum[7] = {0}, lo[7], hi[7], first[7];

  for (int k = 0; k < n; k++) {
    for (int i = 0; i < 7; i++) {
      int v = analogRead(IR_PIN[irFlip > 0.5f ? 6 - i : i]);
      if (k == 0) first[i] = lo[i] = hi[i] = v;
      sum[i] += v;
      lo[i] = min(lo[i], v);
      hi[i] = max(hi[i], v);
    }
  }

  for (int i = 0; i < 7; i++) {
    int avg = n >= 4 ? (sum[i] - lo[i] - hi[i]) / (n - 2) : sum[i] / n;
    if (!filtReady) {
      hist[i][0] = hist[i][1] = hist[i][2] = avg;
      ema[i] = avg;
    }
    hist[i][h] = avg;
    float x = median > 0.5f ? median3(hist[i][0], hist[i][1], hist[i][2]) : avg;
    ema[i] += emaA * (x - ema[i]);

    rawV[i] = first[i];
    filtV[i] = lroundf(ema[i]);

    // 0 = white, 1000 = black. Calibration is stored per physical pin.
    int c = irFlip > 0.5f ? 6 - i : i;
    int norm = 0;
    if (calOk) {
      norm = lroundf((ema[i] - calMin[c]) * 1000.0f / (calMax[c] - calMin[c]));
      if (blackHi < 0.5f) norm = 1000 - norm;
      norm = constrain(norm, 0, 1000);
    }
    normV[i] = norm;
  }
  h = (h + 1) % 3;
  filtReady = true;
}

// ---------------------------------------------------------------- control
float integ, prevErr, dFilt;
bool pidFresh = true;
int8_t latchSide = 0, searchDir = 0;
uint32_t latchAt, searchAt, stateAt, brakeAt, blackSince, lineSince;
bool sqArmed = false, braking = false;
bool deadEnd = false;      // this search began at the end of a line, not at a corner
bool turnedBack = false;   // turned round at a line end: take the next side branch
bool intoBranch = false;   // this search is a turn into a side branch
bool mustLeave = false;    // ... and the old line is still under the middle sensors
int8_t branchSide = 0;     // possible T-junction being checked
uint32_t branchAt;
int newMin[7], newMax[7];

void led(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(RGB_PIN, r, g, b);
#else
  neopixelWrite(RGB_PIN, r, g, b);
#endif
}

void setState(State s) {
  if (s == state) return;
  state = s;
  stateAt = millis();
  switch (s) {
    case IDLE:   led(0, 0, 12);  break;
    case RUN:    led(0, 20, 0);  break;
    case SEARCH: led(25, 10, 0); break;
    case CAL:    led(15, 0, 15); break;
    default:     led(15, 15, 0); break;
  }
}

void stopRobot(const char *why) {
  brake();
  braking = true;
  brakeAt = millis();
  msg = why;
  setState(IDLE);
}

void resetPid() {
  integ = 0;
  dFilt = 0;
  pidFresh = true;
}

// Turn on the spot until the middle sensors find a line. dir: -1 left, 1 right.
void startSearch(int dir, const char *why) {
  searchDir = dir;
  latchSide = 0;
  branchSide = 0;
  mustLeave = intoBranch = false;
  blackSince = lineSince = 0;
  searchAt = millis();
  msg = why;
  setState(SEARCH);
  drive(searchDir * turnSpd, -searchDir * turnSpd);
}

// Remember where the line turns off. The first side seen wins until it expires:
// past the tip of a sharp corner the sensors can briefly suggest the other side.
void rememberSide(int side, uint32_t now) {
  if (latchSide != 0 && latchSide != side && now - latchAt < latchMs) return;
  latchSide = side;
  latchAt = now;
}

void beginRun() {
  resetPid();
  deadEnd = turnedBack = mustLeave = intoBranch = false;
  branchSide = 0;
  latchSide = 0;
  linePos = 0;
  blackSince = lineSince = 0;
  sqArmed = false;  // the start position is itself a black square
  braking = false;
  msg = "Following line";
  setState(RUN);
}

void followLine(float dt) {
  uint32_t now = millis();
  bool on[7];
  int count = 0;
  for (int i = 0; i < 7; i++) {
    on[i] = normV[i] > lineThr;
    count += on[i];
  }

  // --- turning to find the line again (90 degree corners end up here)
  if (state == SEARCH) {
    if (mustLeave && !on[3] && !on[3 + searchDir]) mustLeave = false;
    // Turning into a branch, the old line slides out on the far side: ignore it there.
    bool nearSide = on[3] || on[3 + searchDir], farSide = on[3 - searchDir];
    if (!mustLeave && (nearSide || (farSide && !intoBranch))) {
      if (deadEnd) turnedBack = true;
      deadEnd = intoBranch = false;
      linePos = 0;  // the old position belongs to the line we left
      resetPid();
      msg = "Following line";
      setState(RUN);
    } else if (now - searchAt > lostMs) {
      stopRobot("Stopped: line lost");
      return;
    } else {
      drive(searchDir * turnSpd, -searchDir * turnSpd);
      return;
    }
  }

  // --- no black anywhere: turn towards the corner we just passed
  if (count == 0) {
    bool fresh = latchSide != 0 && now - latchAt < latchMs;
    deadEnd = !fresh && fabsf(linePos) < 1.0f;
    startSearch(fresh ? latchSide : (linePos < 0 ? -1 : 1), "Searching for line");
    return;
  }

  // --- all black: a black square (or a line crossed head-on)
  if (on[0] && on[6] && count >= 6) {
    if (!blackSince) blackSince = now;
    if (sqStop > 0.5f && sqArmed && now - blackSince > sqMs) {
      stopRobot("Stopped: black square");
      return;
    }
    resetPid();
    drive(baseSpd, baseSpd);
    return;
  }
  blackSince = 0;

  // --- wide black on one side: corner or T-junction. Go straight and remember
  //     the side. A T continues straight; a corner loses the line, then pivots.
  //     Widely spaced sensors may show only four black, so black all the way from
  //     the middle to one edge also counts.
  bool toLeft = on[3] && on[2] && on[1] && on[0];
  bool toRight = on[3] && on[4] && on[5] && on[6];
  if (on[0] != on[6] && (toLeft || toRight || (count >= (int)lroundf(wideN) && on[3]))) {
    rememberSide(on[0] ? -1 : 1, now);
    // just after a turn the line crosses the sensors at an angle: not a branch
    bool steady = lineSince && now - lineSince > 300;
    if (turnedBack && tBack > 0.5f && steady) { branchSide = on[0] ? -1 : 1; branchAt = now; }
    resetPid();
    drive(baseSpd, baseSpd);
    return;
  }

  // --- normal line: arm the square detector after 300 ms of it
  if (!lineSince) lineSince = now;
  if (now - lineSince > 300) sqArmed = true;

  // --- two lines side by side (sharp corner or fork): follow the one nearest to
  //     the last position and remember the side of the other. Averaging them would
  //     steer into the gap and lose track of which way the corner goes.
  int first = 0, last = 6, groups = 0;
  float bestD = 99, mid = 0, other = 0;
  for (int i = 0; i < 7; i++) {
    if (!on[i]) continue;
    int j = i;
    while (j < 6 && on[j + 1]) j++;
    float c = (i + j) * 0.5f - 3, d = fabsf(c - linePos);
    groups++;
    if (d < bestD) { other = mid; bestD = d; mid = c; first = i; last = j; }
    else other = c;
    i = j;
  }
  if (groups > 1) rememberSide(other < mid ? -1 : 1, now);
  else { first = 0; last = 6; }

  float sum = 0, wsum = 0;
  for (int i = max(0, first - 1); i <= min(6, last + 1); i++) {
    int v = normV[i];
    if (v >= noiseF) { sum += v; wsum += (float)v * (i - 3); }
  }
  if (sum > 0) linePos = wsum / sum;

  // --- turned back earlier and the line carries on straight past a side branch:
  //     it is a T-junction, so turn into the branch (a corner would lose the line)
  if (branchSide != 0 && now - branchAt > T_CHECK_MS) {
    int side = branchSide;
    branchSide = 0;
    if (groups == 1 && on[3] && fabsf(linePos) < 1.2f) {
      turnedBack = false;
      deadEnd = false;
      startSearch(side, "Taking side branch");
      mustLeave = intoBranch = true;
      return;
    }
  }
  float e = linePos;
  if (pidFresh) { prevErr = e; pidFresh = false; }

  float dRaw = (e - prevErr) / dt;
  prevErr = e;
  dFilt += dAlpha * (dRaw - dFilt);

  if (ki > 0) {
    float lim = 60.0f / ki;  // I term can add at most 60 PWM
    integ = constrain(integ + e * dt, -lim, lim);
  } else {
    integ = 0;
  }

  float corr = kp * e + ki * integ + kd * dFilt;
  float base = baseSpd * (1.0f - slow * min(1.0f, fabsf(e) / 3.0f));
  drive(base + corr, base - corr);
}

void finishCal() {
  uint8_t bad = 0;
  for (int i = 0; i < 7; i++)
    if (newMax[i] - newMin[i] < MIN_CAL_RANGE) bad |= 1 << i;
  badMask = bad;
  if (bad) {
    msg = "Calibration failed: a sensor did not see both white and black";
  } else {
    memcpy(calMin, newMin, sizeof(calMin));
    memcpy(calMax, newMax, sizeof(calMax));
    calOk = true;
    msg = saveCal() ? "Calibration saved" : "Calibrated, but saving to flash failed";
  }
  setState(IDLE);
}

bool buttonPressed() {
  static bool stable = true, last = true;  // start "pressed": a boot hold is not a start
  static uint32_t t = 0;
  bool now = digitalRead(BTN) == LOW;
  if (now != last) { last = now; t = millis(); }
  if (now != stable && millis() - t > 30) {
    stable = now;
    return stable;
  }
  return false;
}

void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  static uint8_t testSide = 0;

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
    uint32_t t0 = micros();
    float dt = constrain((t0 - lastUs) * 1e-6f, 0.001f, 0.05f);
    lastUs = t0;

    readSensors();

    if (buttonPressed()) {
      if (state != IDLE) reqStop = true;
      else if (!calOk) msg = "Calibrate first";
      else { msg = "Starting in 1 s"; setState(ARMED); }
    }

    // stop always beats every other request
    if (reqStop) {
      reqStop = false;
      reqStart = false;
      reqCal = false;
      reqTest = 0;
      stopRobot("Stopped");
    } else if (state == IDLE) {
      if (reqStart) {
        if (calOk) beginRun();
        else msg = "Calibrate first";
      } else if (reqCal) {
        for (int i = 0; i < 7; i++) { newMin[i] = 4095; newMax[i] = 0; }
        badMask = 0;
        braking = false;
        drive(0, 0);
        msg = "Slide the robot by hand across the line";
        setState(CAL);
      } else if (reqTest) {
        testSide = reqTest;
        braking = false;
        msg = testSide == 1 ? "Left wheel should roll forward" : "Right wheel should roll forward";
        setState(MTEST);
      }
      reqStart = false;
      reqCal = false;
      reqTest = 0;
    } else {
      reqStart = false;
      reqCal = false;
      reqTest = 0;
    }

    uint32_t inState = millis() - stateAt;
    switch (state) {
      case ARMED:
        if (inState > 1000) beginRun();
        break;
      case RUN:
      case SEARCH:
        followLine(dt);
        break;
      case CAL:
        for (int i = 0; i < 7; i++) {
          int c = irFlip > 0.5f ? 6 - i : i;
          newMin[c] = min(newMin[c], (int)filtV[i]);
          newMax[c] = max(newMax[c], (int)filtV[i]);
        }
        if (inState > CAL_MS) finishCal();
        break;
      case MTEST:
        if (inState > 700) stopRobot("Motor test done");
        else drive(testSide == 1 ? turnSpd : 0, testSide == 2 ? turnSpd : 0);
        break;
      default:
        if (braking && millis() - brakeAt > 300) { braking = false; drive(0, 0); }
        break;
    }
    workUs = micros() - t0;
  }
}

// ---------------------------------------------------------------- OLED (core 0)
// Calibrated: bars and numbers show blackness 0-99, triangle = line position.
// Not calibrated: they show the filtered ADC reading scaled to 0-99.
Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000, 400000);

bool oledPresent() {
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

void drawOled() {
  const int TOP = 10, H = 36;  // bar area
  bool cal = calOk;
  float sum = 0, wsum = 0;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  oled.print(STATE_NAME[state]);

  for (int i = 0; i < 7; i++) {
    int x = 1 + i * 18;
    int v = cal ? normV[i] : filtV[i] * 1000 / 4095;
    bool on = cal && v > lineThr;
    if (cal && v >= noiseF) { sum += v; wsum += (float)v * (i - 3); }

    int h = constrain(v * (H - 2) / 1000, 0, H - 2);
    oled.drawRect(x, TOP, 16, H, SSD1306_WHITE);
    oled.fillRect(x + 1, TOP + H - 1 - h, 14, h, SSD1306_WHITE);

    // number under the bar, inverted when the sensor sees black
    if (on) oled.fillRect(x, 54, 16, 10, SSD1306_WHITE);
    oled.setTextColor(on ? SSD1306_BLACK : SSD1306_WHITE);
    int pct = constrain(v / 10, 0, 99);
    oled.setCursor(x + (pct > 9 ? 2 : 5), 56);
    oled.print(pct);
  }

  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(92, 0);
  if (!cal) {
    oled.print("NO CAL");
  } else if (sum > 0) {
    float pos = wsum / sum;
    oled.printf("%+.2f", pos);
    int cx = 9 + lroundf((pos + 3) * 18);
    oled.fillTriangle(cx, 47, cx - 4, 52, cx + 4, 52, SSD1306_WHITE);
  } else {
    oled.print("NoLine");
  }
  oled.display();
}

void oledTask(void *) {
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  bool ready = false;
  for (;;) {
    if (!oledPresent()) {  // missing or unplugged: robot still works, keep retrying
      ready = false;
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    if (!ready) {
      if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false)) {
        Serial.println("OLED: out of memory");
        vTaskDelete(NULL);
      }
      oled.setTextWrap(false);
      ready = true;
    }
    drawOled();
    vTaskDelay(pdMS_TO_TICKS(80));  // about 10 frames per second
  }
}

// ---------------------------------------------------------------- web server (core 0)
WebServer server(80);

void sendParams() {
  String s = "[";
  for (int i = 0; i < NP; i++) {
    if (i) s += ',';
    s += String("{\"k\":\"") + P[i].key + "\",\"g\":\"" + P[i].group + "\",\"l\":\"" + P[i].label +
         "\",\"v\":" + String(*P[i].v, 3) + ",\"d\":" + String(P[i].def, 3) + ",\"mn\":" + String(P[i].mn, 3) +
         ",\"mx\":" + String(P[i].mx, 3) + ",\"st\":" + String(P[i].step, 3) + "}";
  }
  s += "]";
  server.send(200, "application/json", s);
}

void sendData() {
  char b[420];
  int n = snprintf(b, sizeof(b),
                   "{\"st\":\"%s\",\"msg\":\"%s\",\"cal\":%d,\"bad\":%d,\"pos\":%.3f,\"l\":%d,\"r\":%d,\"us\":%lu",
                   STATE_NAME[state], msg, calOk ? 1 : 0, badMask, linePos, outL, outR, (unsigned long)workUs);
  const char *names[3] = {"raw", "filt", "norm"};
  volatile int *arr[3] = {rawV, filtV, normV};
  for (int a = 0; a < 3; a++) {
    n += snprintf(b + n, sizeof(b) - n, ",\"%s\":[", names[a]);
    for (int i = 0; i < 7; i++) n += snprintf(b + n, sizeof(b) - n, "%s%d", i ? "," : "", arr[a][i]);
    n += snprintf(b + n, sizeof(b) - n, "]");
  }
  snprintf(b + n, sizeof(b) - n, "}");
  server.send(200, "application/json", b);
}

void handleSet() {
  String k = server.arg("k"), vs = server.arg("v");
  char *end;
  float v = strtof(vs.c_str(), &end);
  if (vs.length() == 0 || *end || !isfinite(v)) { server.send(400, "text/plain", "Not a number"); return; }
  for (int i = 0; i < NP; i++) {
    if (k == P[i].key) {
      *P[i].v = constrain(v, P[i].mn, P[i].mx);
      server.send(200, "text/plain", String(*P[i].v, 3));
      return;
    }
  }
  server.send(404, "text/plain", "Unknown setting");
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "stop") reqStop = true;
  else if (c == "start") reqStart = true;
  else if (c == "cal") reqCal = true;
  else if (c == "testL") reqTest = 1;
  else if (c == "testR") reqTest = 2;
  else if (c == "save" || c == "defaults") {
    // Flash writes pause both cores, so never do them while moving.
    if (state != IDLE) { server.send(409, "text/plain", "Stop the robot first"); return; }
    if (c == "save") {
      bool ok = saveParams();
      server.send(ok ? 200 : 500, "text/plain", ok ? "Saved to flash" : "Saving failed");
      return;
    }
    for (int i = 0; i < NP; i++) *P[i].v = P[i].def;
    server.send(200, "text/plain", "Defaults loaded (not saved yet)");
    return;
  } else { server.send(400, "text/plain", "Unknown command"); return; }
  server.send(200, "text/plain", "OK");
}

void webTask(void *) {
  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.printf("Wi-Fi %s: %s -> http://%s\n", ok ? "ready" : "FAILED", AP_SSID,
                WiFi.softAPIP().toString().c_str());
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
  server.on("/params", HTTP_GET, sendParams);
  server.on("/data", HTTP_GET, sendData);
  server.on("/set", HTTP_POST, handleSet);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ----------------------------------------------------------------
void setup() {
  const uint8_t outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2};
  for (uint8_t p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(BTN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(50);

  loadAll();
  pwmInit();
  drive(0, 0);
  analogReadResolution(12);
  led(0, 0, 12);

  bool wifiOff = digitalRead(BTN) == LOW;
  if (!calOk) msg = "Calibrate first";

  xTaskCreatePinnedToCore(controlTask, "control", 6144, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(oledTask, "oled", 4096, NULL, 1, NULL, 0);
  if (wifiOff) Serial.println("Button held at boot: Wi-Fi OFF");
  else xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}

void loop() { vTaskDelay(portMAX_DELAY); }
