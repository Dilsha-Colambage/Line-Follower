// RoboPath - line following, junction map, pick and place.
// ESP32-S3 DevKitC-1, 7x analog IR, TB6612FNG, 2 encoders, 3x VL53L0X, 2 servos, SSD1306.
// Libraries: "ESP32Encoder", "Adafruit VL53L0X", "Adafruit SSD1306".  Arduino core 3.x.
// Flash through the COM port. Keep "USB CDC On Boot" DISABLED: GPIO 20 is the lift servo.
//
// Tuner:  Wi-Fi "RoboPath-Tuner" / 12345678  ->  http://192.168.4.1
// Button: press = start (after 1 s) / stop.  Hold during reset = Wi-Fi OFF (official runs).
//
// brain.h   decisions, map, pick and place (also runs in testing/sim on a PC)
// wall.h    wall following for the maze (has its own test button on the web page)
// mission.h joins both for the full run
// params.h  every tunable value
// Core 1: sensors + decisions + motors (200 Hz).   Core 0: ToF + OLED + web page.

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_VL53L0X.h>
#include <ESP32Encoder.h>
#include "brain.h"
#include "wall.h"
#include "mission.h"
#include "web_page.h"

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Install the esp32 board package version 3.x"
#endif

// ---------------------------------------------------------------- pins
const uint8_t IR_PIN[7] = {1, 2, 4, 5, 6, 7, 8};
const uint8_t PWMA = 38, AIN1 = 39, AIN2 = 45;  // left
const uint8_t PWMB = 42, BIN1 = 40, BIN2 = 41;  // right
const uint8_t ENC_LA = 13, ENC_LB = 14, ENC_RA = 18, ENC_RB = 21;
const uint8_t SERVO_GRIP = 9, SERVO_LIFT = 20;
const uint8_t XSHUT[3] = {15, 16, 17};  // left, front, right
const uint8_t BTN = 10, RGB_PIN = 48;
const uint8_t I2C_SDA = 11, I2C_SCL = 12, OLED_ADDR = 0x3C;

const char *AP_SSID = "RoboPath-Tuner";
const char *AP_PASS = "12345678";
const uint32_t PERIOD_MS = 5;   // control loop: 200 Hz
const uint32_t CAL_MS = 6000;
const int MIN_CAL_RANGE = 250;  // ADC counts needed between white and black
const char *NVS_NS = "robopath2";

// ---------------------------------------------------------------- shared state
enum App : uint8_t { IDLE, ARMED, RUN, CAL, MTEST };
volatile App app = IDLE;
const char *volatile msg = "Ready";
volatile bool reqFull = false;
volatile bool reqStart = false, reqStop = false, reqCal = false;
volatile uint8_t reqTest = 0;  // 1 left, 2 right, 3 drive 1 m, 4 spin 5 turns, 5 wall following
volatile uint8_t reqGrip = 0;  // 1 open, 2 close, 3 up, 4 down
volatile bool calOk = false;
volatile uint8_t badMask = 0;
volatile uint32_t workUs = 0;

// index 0 is always the robot's LEFT sensor
volatile int rawV[7], filtV[7], normV[7];
volatile int outL = 0, outR = 0;
volatile int tofMm[3] = {-1, -1, -1};  // left, front, right; -1 = nothing in range or no sensor
volatile uint32_t tofSeq[3] = {0}, tofAt[3] = {0};  // readings so far, time of the last one
volatile uint8_t tofOk = 0;

int calMin[7], calMax[7];
Brain brain;
WallFollower wall;
Mission mission{brain, wall};
bool wallRun = false;  // wall following test: RUN drives only the wall follower
WheelPI piL, piR;
ESP32Encoder encL, encR;

const char *stateName() {
  switch (app) {
    case ARMED: return "STARTING";
    case CAL:   return "CALIBRATING";
    case MTEST: return "MOTOR TEST";
    case RUN:   return wallRun ? "WALL TEST" : MODE_NAME[brain.mode];
    default:    return "IDLE";
  }
}

// ---------------------------------------------------------------- storage
bool loadCal(const char *ns) {
  Preferences pr;
  if (!pr.begin(ns, true)) return false;
  bool ok = pr.getBytesLength("cMin") == sizeof(calMin) && pr.getBytesLength("cMax") == sizeof(calMax);
  if (ok) {
    pr.getBytes("cMin", calMin, sizeof(calMin));
    pr.getBytes("cMax", calMax, sizeof(calMax));
  }
  pr.end();
  return ok;
}

void loadAll() {
  for (int i = 0; i < NP; i++) *P[i].v = P[i].def;
  Preferences pr;
  if (pr.begin(NVS_NS, true)) {
    for (int i = 0; i < NP; i++) {
      float v = pr.getFloat(P[i].key, P[i].def);
      if (isfinite(v)) *P[i].v = constrain(v, P[i].mn, P[i].mx);
    }
    pr.end();
  }
  calOk = loadCal(NVS_NS) || loadCal("linetest");  // reuse LineFollowTest's calibration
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
void motor(bool left, float pwm) {
  int cmd = lroundf(constrain(pwm, -maxPwm, maxPwm));
  bool fwd = (cmd >= 0) != ((left ? invL : invR) > 0.5f);
  digitalWrite(left ? AIN1 : BIN1, cmd != 0 && fwd);
  digitalWrite(left ? AIN2 : BIN2, cmd != 0 && !fwd);
  ledcWrite(left ? PWMA : PWMB, abs(cmd));
  if (left) outL = cmd; else outR = cmd;
}

void coast() { motor(true, 0); motor(false, 0); }

void brake() {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  ledcWrite(PWMA, 255); ledcWrite(PWMB, 255);
  outL = 0;
  outR = 0;
}

// ---------------------------------------------------------------- servos
float gripNow = -1, liftNow = -1;  // current angle, -1 = not driven yet

void servoStep(uint8_t pin, float &cur, float goal, float dt) {
  if (cur < 0) {
    if (!ledcAttach(pin, 50, 14)) return;
    cur = goal;
  }
  float d = servoSpd * dt;
  cur += constrain(goal - cur, -d, d);
  float us = 500 + cur * 1900 / 180;
  ledcWrite(pin, lroundf(us * 16384 / 20000));
}

void updateServos(float dt) {
  if (gripOn < 0.5f) {
    if (gripNow >= 0) { ledcDetach(SERVO_GRIP); ledcDetach(SERVO_LIFT); gripNow = liftNow = -1; }
    return;
  }
  servoStep(SERVO_GRIP, gripNow, brain.jawOpen ? gOpen : gClose, dt);
  servoStep(SERVO_LIFT, liftNow, brain.armDown ? aDown : aUp, dt);
}

// ---------------------------------------------------------------- IR sensors (same as LineFollowTest)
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
uint32_t stateAt, brakeAt;
bool braking = false;
int newMin[7], newMax[7];

void led(uint8_t r, uint8_t g, uint8_t b) { rgbLedWrite(RGB_PIN, r, g, b); }

void setApp(App a) {
  app = a;
  stateAt = millis();
  switch (a) {
    case IDLE: led(0, 0, 12);  break;
    case RUN:  led(0, 20, 0);  break;
    case CAL:  led(15, 0, 15); break;
    default:   led(15, 15, 0); break;
  }
}

void stopRobot(const char *why) {
  brake();
  braking = true;
  brakeAt = millis();
  brain.halt(why);
  wall.halt(why);
  wallRun = false;
  msg = why;
  setApp(IDLE);
}

void startRun() {  // brain.begin() or brain.test() comes first
  piL.reset();
  piR.reset();
  braking = false;
  setApp(RUN);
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
  setApp(IDLE);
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

// Full power but the wheel does not turn the right way: broken or reversed encoder, or stuck.
bool wheelFault(uint32_t &since, float target, int pwm, float speed) {
  bool bad = fabsf(target) > 30 && abs(pwm) > 110 && speed * (target > 0 ? 1 : -1) < 8;
  if (!bad) since = millis();
  return millis() - since > 400;
}

void handleRequests(uint8_t &testSide) {
  if (buttonPressed()) {
    if (app != IDLE) reqStop = true;
    else if (!calOk) msg = "Calibrate first";
    else { msg = "Starting in 1 s"; setApp(ARMED); }
  }
  if (reqStop) {  // stop always beats every other request
    reqStop = false;
    stopRobot("Stopped");
  } else if (app == IDLE) {
    if (reqStart || reqFull) {
      if (calOk) { bool all = reqFull; brain.begin(); brain.full = all; startRun(); }
      else msg = "Calibrate first";
    } else if (reqCal) {
      for (int i = 0; i < 7; i++) { newMin[i] = 4095; newMax[i] = 0; }
      badMask = 0;
      braking = false;
      coast();
      msg = "Slide the robot by hand across the line";
      setApp(CAL);
    } else if (reqTest == 1 || reqTest == 2) {
      testSide = reqTest;
      braking = false;
      msg = testSide == 1 ? "Left wheel should roll forward" : "Right wheel should roll forward";
      setApp(MTEST);
    } else if (reqTest == 5) {
      if (tofOk != 7) msg = "Wall following needs all three ToF sensors";
      else { wall.begin(); wallRun = true; startRun(); }
    } else if (reqTest) {
      brain.test(reqTest == 4);
      startRun();
    } else if (reqGrip) {
      if (gripOn < 0.5f) msg = "Switch on 'Gripper fitted' first";
      else if (reqGrip <= 2) brain.jawOpen = reqGrip == 1;
      else brain.armDown = reqGrip == 4;
    }
  }
  reqStart = false;
  reqFull = false;
  reqCal = false;
  reqTest = 0;
  reqGrip = 0;
}

void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros(), tofSeen[3] = {0}, faultL = 0, faultR = 0;
  int64_t lastL = 0, lastR = 0;
  uint8_t testSide = 0;

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
    uint32_t t0 = micros();
    float dt = constrain((t0 - lastUs) * 1e-6f, 0.001f, 0.05f);
    lastUs = t0;

    readSensors();
    int64_t cl = encL.getCount(), cr = encR.getCount();
    float dL = (cl - lastL) * 1000.0f / tpmL * (encInvL > 0.5f ? -1 : 1);
    float dR = (cr - lastR) * 1000.0f / tpmR * (encInvR > 0.5f ? -1 : 1);
    lastL = cl;
    lastR = cr;

    handleRequests(testSide);

    int norm[7];
    for (int i = 0; i < 7; i++) norm[i] = normV[i];
    int mm[3];
    uint8_t fresh = 0;
    for (int i = 0; i < 3; i++) {
      uint32_t q = tofSeq[i];
      mm[i] = tofMm[i];
      if (q != tofSeen[i]) fresh |= 1 << i;
      tofSeen[i] = q;
      if (wall.running && (int32_t)(millis() - tofAt[i]) > 300) wall.halt("Stopped: a ToF sensor went silent");
    }
    if (wallRun) wall.tick(dL, dR, mm, fresh, dt, millis());
    else mission.tick(norm, dL, dR, mm, fresh, dt, millis());

    uint32_t inState = millis() - stateAt;
    switch (app) {
      case ARMED:
        if (inState > 1000) { brain.begin(); brain.full = btnFull > 0.5f; startRun(); }
        break;
      case RUN: {
        msg = wallRun ? wall.msg : brain.msg;
        if (wallRun ? !wall.running : brain.mode == M_IDLE) { stopRobot(msg); break; }
        float rv = wallRun ? wall.v : mission.v(), rw = wallRun ? wall.w : mission.w();
        float tl = rv - rw * track / 2, tr = rv + rw * track / 2;
        motor(true, piL.update(tl, dL, dt));
        motor(false, piR.update(tr, dR, dt));
        if (wheelFault(faultL, tl, outL, piL.speed)) stopRobot("Stopped: left wheel stuck or encoder wrong");
        else if (wheelFault(faultR, tr, outR, piR.speed)) stopRobot("Stopped: right wheel stuck or encoder wrong");
        break;
      }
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
        else { motor(true, testSide == 1 ? 100 : 0); motor(false, testSide == 2 ? 100 : 0); }
        break;
      default:
        if (braking && millis() - brakeAt > 300) { braking = false; coast(); }
        break;
    }
    if (app != RUN) faultL = faultR = millis();
    updateServos(dt);
    workUs = micros() - t0;
  }
}

// ---------------------------------------------------------------- Wi-Fi (core 0)
// The robot's own network is always on. It also joins the network saved from the web page.
// Name and password are kept only in the robot's flash, never in the code.
char netSsid[33] = "", netPass[65] = "";
volatile uint32_t netIp = 0;  // address on the joined network, 0 = not joined
bool netTrying = false;
uint32_t netAt = 0;

void netTry() {
  WiFi.disconnect();
  netIp = 0;
  netTrying = netSsid[0] != 0;
  netAt = millis();
  if (netTrying) WiFi.begin(netSsid, netPass[0] ? netPass : nullptr);
}

void netBegin() {
  Preferences pr;
  if (pr.begin("robonet", true)) {
    pr.getString("ssid", netSsid, sizeof(netSsid));
    pr.getString("pass", netPass, sizeof(netPass));
    pr.end();
  }
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(false);  // netTick decides when to try
  bool ok = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.printf("Wi-Fi %s: %s -> http://%s\n", ok ? "ready" : "FAILED", AP_SSID, WiFi.softAPIP().toString().c_str());
  if (MDNS.begin("robopath")) MDNS.addService("http", "tcp", 80);
  netTry();
}

void netTick() {
  static uint32_t last = 0;
  if (!netSsid[0] || millis() - last < 250) return;
  last = millis();
  if (WiFi.status() == WL_CONNECTED) {
    uint32_t ip = WiFi.localIP();
    if (ip && ip != netIp) Serial.printf("Joined network -> http://%s or http://robopath.local\n", WiFi.localIP().toString().c_str());
    netIp = ip;
    netTrying = false;
    netAt = millis();
    return;
  }
  netIp = 0;
  if (netTrying) {
    if (millis() - netAt > 15000) { WiFi.disconnect(); netTrying = false; netAt = millis(); }
  } else if (millis() - netAt > 10000 && WiFi.softAPgetStationNum() == 0) {
    netTry();  // searching disturbs our own network, so only while nobody uses it
  }
}

// ---------------------------------------------------------------- I2C task (core 0): ToF + OLED
// Both share one bus, so one task owns it and the control loop never waits for it.
Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000, 400000);
Adafruit_VL53L0X tof[3];

void tofBegin() {
  for (uint8_t p : XSHUT) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  vTaskDelay(pdMS_TO_TICKS(20));
  const char *name[3] = {"left", "front", "right"};
  for (int i = 0; i < 3; i++) {  // wake them one by one to give each its own address
    for (int attempt = 1; attempt <= 4; attempt++) {
      digitalWrite(XSHUT[i], HIGH);
      vTaskDelay(pdMS_TO_TICKS(20));
      if (tof[i].begin(0x30 + i, false, &Wire) && tof[i].startRangeContinuous(35)) {
        tofOk = tofOk | (1 << i);
        Serial.printf("ToF %s OK, attempt %d\n", name[i], attempt);
        break;
      }
      digitalWrite(XSHUT[i], LOW);  // switch it off so it cannot disturb the others
      vTaskDelay(pdMS_TO_TICKS(50));
      if (attempt == 4) Serial.printf("ToF %s NOT FOUND: check its wiring\n", name[i]);
    }
  }
}

void tofRead() {
  static uint32_t lastOk[3] = {0};
  for (int i = 0; i < 3; i++) {
    if (!(tofOk >> i & 1)) continue;
    if (tof[i].isRangeComplete()) {
      uint16_t mm = tof[i].readRangeResult();
      tofMm[i] = mm < 2000 ? mm : -1;
      lastOk[i] = millis();
      tofAt[i] = millis();
      tofSeq[i] = tofSeq[i] + 1;
    } else if (millis() - lastOk[i] > 300 && tofMm[i] >= 0) {  // sensor went silent
      tofMm[i] = -1;
      tofSeq[i] = tofSeq[i] + 1;  // tofAt stays old: that is how a silent sensor is noticed
    }
  }
}

bool oledPresent() {
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

void drawOled() {
  bool cal = calOk;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0);
  oled.print(stateName());
  for (int i = 0; i < 7; i++) {
    int v = cal ? normV[i] : filtV[i] * 1000 / 4095;
    int x = 1 + i * 18, h = constrain(v * 28 / 1000, 0, 28);
    oled.drawRect(x, 10, 16, 30, SSD1306_WHITE);
    oled.fillRect(x + 1, 39 - h, 14, h, SSD1306_WHITE);
  }
  oled.setCursor(0, 44);
  oled.printf("L%d F%d R%d", tofMm[0], tofMm[1], tofMm[2]);
  oled.setCursor(0, 55);
  if (app == IDLE && netIp && millis() / 3000 % 2) oled.print(IPAddress(netIp).toString());
  else if (!cal) oled.print("NOT CALIBRATED");
  else oled.printf("pos%+3d nodes%d %s", (int)brain.pos, brain.nNodes, brain.carrying ? "BOX" : "");
  oled.display();
}

void i2cTask(void *) {
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  tofBegin();
  Wire.setClock(400000);
  bool ready = false;
  uint32_t lastDraw = 0;
  for (;;) {
    tofRead();
    if (millis() - lastDraw > (ready ? 150 : 1000)) {
      lastDraw = millis();
      if (!oledPresent()) ready = false;  // unplugged: the robot still works
      else {
        if (!ready) ready = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false);
        if (ready) { oled.setTextWrap(false); drawOled(); }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---------------------------------------------------------------- web server (core 0)
WebServer server(80);
int64_t encMarkL = 0, encMarkR = 0;
bool encMarked = false;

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
  char b[720];
  int n = snprintf(b, sizeof(b),
                   "{\"st\":\"%s\",\"msg\":\"%s\",\"cal\":%d,\"bad\":%d,\"pos\":%.1f,\"l\":%d,\"r\":%d,\"us\":%lu,"
                   "\"tok\":%d,\"sl\":%d,\"sr\":%d,\"tof\":[%d,%d,%d],\"box\":%d,\"run\":%d,\"el\":%lld,\"er\":%lld",
                   stateName(), msg, calOk ? 1 : 0, badMask, brain.pos, outL, outR, (unsigned long)workUs,
                   (int)tofOk, (int)piL.speed, (int)piR.speed, tofMm[0], tofMm[1], tofMm[2], brain.carrying ? 1 : 0,
                   app == RUN ? 1 : 0, (long long)encL.getCount(), (long long)encR.getCount());
  n += snprintf(b + n, sizeof(b) - n, ",\"net\":%d,\"ip\":\"%s\"", netIp ? 2 : netSsid[0] ? 1 : 0,
                netIp ? IPAddress(netIp).toString().c_str() : "");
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

// Live map: only the trail points the page does not have yet, plus all junctions.
void sendMap() {
  uint32_t run = brain.runId;
  int total = brain.nTrail, from = server.arg("from").toInt();
  if ((uint32_t)server.arg("run").toInt() != run || from < 0 || from > total) from = 0;
  int to = min(total, from + 250);
  String s;
  s.reserve(9000);
  s += "{\"run\":" + String(run) + ",\"from\":" + String(from) + ",\"total\":" + String(total);
  s += ",\"x\":" + String(brain.x, 0) + ",\"y\":" + String(brain.y, 0) + ",\"th\":" + String(brain.th, 3);
  s += ",\"ax\":" + String(irAxle, 0) + ",\"pitch\":" + String(irPitch, 1) + ",\"p\":[";
  char b[48];
  for (int i = from; i < to; i++) {
    const Trail &t = brain.trail[i];
    snprintf(b, sizeof(b), "%s%d,%d,%d,%d,%d", i > from ? "," : "", t.x, t.y, t.th10, t.mask, t.flags);
    s += b;
  }
  s += "],\"n\":[";
  int nn = brain.nNodes;
  for (int i = 0; i < nn; i++) {
    const Node &k = brain.node[i];
    snprintf(b, sizeof(b), "%s[%d,%d,%d,[", i ? "," : "", k.type, (int)k.x, (int)k.y);
    s += b;
    for (int j = 0; j < k.n; j++) {
      snprintf(b, sizeof(b), "%s%.2f,%d", j ? "," : "", k.e[j].dir, k.e[j].dead ? 2 : k.e[j].used ? 1 : 0);
      s += b;
    }
    s += "]]";
  }
  s += "]}";
  server.send(200, "application/json", s);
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

// Robot rolled exactly 1 m forward by hand between the two button presses.
void encoderMetre() {
  if (!encMarked) { server.send(409, "text/plain", "Press 'Encoder: start' first"); return; }
  int64_t l = encL.getCount() - encMarkL, r = encR.getCount() - encMarkR;
  if (llabs(l) < 500 || llabs(r) < 500) { server.send(409, "text/plain", "An encoder hardly moved: check its wiring"); return; }
  encMarked = false;
  encInvL = l < 0;
  encInvR = r < 0;
  tpmL = llabs(l);
  tpmR = llabs(r);
  server.send(200, "text/plain", "Counts per metre: left " + String(tpmL, 0) + ", right " + String(tpmR, 0) + ". Now press Save settings.");
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "stop") { reqStop = true; server.send(200, "text/plain", "OK"); return; }
  if (app != IDLE) { server.send(409, "text/plain", "Stop the robot first"); return; }
  if (c == "start") reqStart = true;
  else if (c == "full") reqFull = true;
  else if (c == "cal") reqCal = true;
  else if (c == "testL") reqTest = 1;
  else if (c == "testR") reqTest = 2;
  else if (c == "metre") reqTest = 3;
  else if (c == "spin") reqTest = 4;
  else if (c == "wall") reqTest = 5;
  else if (c == "gOpen") reqGrip = 1;
  else if (c == "gClose") reqGrip = 2;
  else if (c == "gUp") reqGrip = 3;
  else if (c == "gDown") reqGrip = 4;
  else if (c == "encA") {
    encMarkL = encL.getCount();
    encMarkR = encR.getCount();
    encMarked = true;
    server.send(200, "text/plain", "Now roll the robot exactly 1 m forward by hand, then press 'Encoder: 1 m done'");
    return;
  } else if (c == "encB") { encoderMetre(); return; }
  else if (c == "save") {
    bool ok = saveParams();
    server.send(ok ? 200 : 500, "text/plain", ok ? "Saved to flash" : "Saving failed");
    return;
  } else if (c == "defaults") {
    for (int i = 0; i < NP; i++) *P[i].v = P[i].def;
    server.send(200, "text/plain", "Defaults loaded (not saved yet)");
    return;
  } else { server.send(400, "text/plain", "Unknown command"); return; }
  server.send(200, "text/plain", "OK");
}

// Save the network to join. An empty name = forget it.
void handleWifi() {
  if (app != IDLE) { server.send(409, "text/plain", "Stop the robot first"); return; }
  String n = server.arg("n"), p = server.arg("p");
  if (n.length() > 32) { server.send(400, "text/plain", "Network name is too long"); return; }
  if (n.length() && p.length() && (p.length() < 8 || p.length() > 63)) { server.send(400, "text/plain", "The password must have 8 to 63 characters"); return; }
  Preferences pr;
  bool ok = pr.begin("robonet", false);
  if (ok) {
    if (n.length()) {
      ok = pr.putString("ssid", n) == n.length();
      pr.putString("pass", p);
      ok = ok && pr.getString("pass", "") == p;
    } else {
      pr.clear();
      p = "";
    }
    pr.end();
  }
  if (!ok) { server.send(500, "text/plain", "Saving failed"); return; }
  strlcpy(netSsid, n.c_str(), sizeof(netSsid));
  strlcpy(netPass, p.c_str(), sizeof(netPass));
  server.send(200, "text/plain", n.length() ? "Saved. Joining now; this page may drop out for a few seconds" : "Network forgotten");
  delay(300);  // let the answer reach the page first
  netTry();
}

void webTask(void *) {
  netBegin();
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
  server.on("/params", HTTP_GET, sendParams);
  server.on("/data", HTTP_GET, sendData);
  server.on("/map", HTTP_GET, sendMap);
  server.on("/set", HTTP_POST, handleSet);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.on("/wifi", HTTP_POST, handleWifi);
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();
  for (;;) {
    server.handleClient();
    netTick();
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
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  coast();
  analogReadResolution(12);
  ESP32Encoder::useInternalWeakPullResistors = puType::none;  // the motor boards have pull-ups
  encL.attachFullQuad(ENC_LA, ENC_LB);
  encR.attachFullQuad(ENC_RA, ENC_RB);
  encL.clearCount();
  encR.clearCount();
  led(0, 0, 12);

  bool wifiOff = digitalRead(BTN) == LOW;
  if (!calOk) msg = "Calibrate first";

  xTaskCreatePinnedToCore(controlTask, "control", 8192, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(i2cTask, "i2c", 6144, NULL, 1, NULL, 0);
  if (wifiOff) Serial.println("Button held at boot: Wi-Fi OFF");
  else xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}

void loop() { vTaskDelay(portMAX_DELAY); }
