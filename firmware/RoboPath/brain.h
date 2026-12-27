#pragma once
// Decisions: line following, junctions, map, pick and place.
// No Arduino code here, so testing/sim can run exactly this file on a PC.
//
// Robot pose: x forward from the start, y to the left, th anticlockwise (radians).
// Sensor 0 is the LEFT one. Line position is in mm, positive = line on the right.
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "params.h"

const float PI_F = 3.14159265f;
const float DEG = PI_F / 180.0f;

inline float wrapA(float a) {
  while (a > PI_F) a -= 2 * PI_F;
  while (a <= -PI_F) a += 2 * PI_F;
  return a;
}
inline float clampF(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// ---------------------------------------------------------------- wheel speed control
struct WheelPI {
  float integ = 0, speed = 0;
  void reset() { integ = 0; }
  // target and return value: mm/s in, PWM out. moved = mm since the last call.
  float update(float target, float moved, float dt) {
    speed += 0.35f * (moved / dt - speed);
    if (fabsf(target) < 1) { integ = 0; return 0; }
    float err = target - speed;
    float ff = wFf * target + (target > 0 ? minPwm : -minPwm);
    float out = ff + wKp * err + integ;
    if (fabsf(out) < maxPwm || out * err < 0) integ = clampF(integ + wKi * err * dt, -120, 120);
    return clampF(ff + wKp * err + integ, -maxPwm, maxPwm);
  }
};

// ---------------------------------------------------------------- map
enum NodeType : uint8_t { N_START, N_JUNCTION, N_END, N_SQUARE, N_BOX };
struct Exit {
  float dir;     // direction on the map
  int8_t to;     // node at the other end, -1 = unknown
  uint8_t used;  // times driven; 0 = not tried yet
  bool dead;     // turned there but found no line
};
struct Node {
  NodeType type;
  float x, y;
  uint8_t n;
  Exit e[6];
};
struct Trail { int16_t x, y, th10; uint8_t mask, flags; };  // th10 = 0.1 degrees

const int MAX_NODES = 60;
const int MAX_TRAIL = 3000;  // one point per cm: 30 m

enum Mode : uint8_t { M_IDLE, M_LEAVE, M_FOLLOW, M_CREEP, M_ADVANCE, M_TURN, M_GAP, M_RECOVER, M_PICK, M_DROP, M_TEST };
const char *const MODE_NAME[] = {"IDLE", "LEAVING START", "FOLLOWING", "CHECKING JUNCTION", "TO JUNCTION", "TURNING",
                                 "CROSSING GAP", "SEARCHING", "PICKING UP", "PLACING", "TEST MOVE"};

struct Brain {
  // outputs
  float v = 0, w = 0;                       // wanted speed mm/s and turn rate rad/s
  bool armDown = false, jawOpen = false;
  Mode mode = M_IDLE;
  const char *msg = "Ready";
  bool carrying = false, finished = false;
  // pose, map
  float x = 0, y = 0, th = 0, pos = 0;
  Node node[MAX_NODES];
  volatile int nNodes = 0;
  Trail trail[MAX_TRAIL];
  volatile int nTrail = 0;
  volatile uint32_t runId = 0;
  int dropNode = -1;

  // ---- sensors
  bool on[7];
  int count, groups, maxRun;
  float ds, dth, dt;

  void look(const int *norm) {
    count = groups = maxRun = 0;
    int first = 0, last = 6;
    float best = 1e9f;
    for (int i = 0; i < 7; i++) { on[i] = norm[i] > lineThr; count += on[i]; }
    for (int i = 0; i < 7; i++) {
      if (!on[i]) continue;
      int j = i;
      while (j < 6 && on[j + 1]) j++;
      groups++;
      if (j - i + 1 > maxRun) maxRun = j - i + 1;
      float c = ((i + j) * 0.5f - 3) * irPitch, d = fabsf(c - pos);
      if (d < best) { best = d; first = i; last = j; }
      i = j;
    }
    if (!count) return;  // keep the last position
    float sum = 0, ws = 0;
    for (int i = first > 0 ? first - 1 : 0; i <= last + 1 && i < 7; i++)
      if (norm[i] >= noiseF) { sum += norm[i]; ws += (float)norm[i] * (i - 3); }
    if (sum > 0) pos = ws / sum * irPitch;
  }
  // black much wider than a line, or two lines side by side
  bool wide() const { return maxRun >= 4 || groups >= 2; }
  int middle5() const { return on[1] + on[2] + on[3] + on[4] + on[5]; }

  // ---- movement helpers
  float holdTh = 0, wantV = 0, wantW = 0, s = 0, turned = 0;
  uint32_t now = 0, stepAt = 0;
  int step = 0;

  void set(float vv, float ww) { wantV = vv; wantW = ww; }
  void straight(float speed) { set(speed, clampF(5 * wrapA(holdTh - th), -1.5f, 1.5f)); }
  // Drive a distance (negative = reverse) measured from when s was last zeroed.
  bool driveTo(float dist, float speed) {
    float rem = dist - s;
    if (fabsf(dist) < 1 || (dist > 0 ? rem <= 1 : rem >= -1)) { set(0, 0); return true; }
    float sp = fminf(speed, sqrtf(accel * fabsf(rem)) + 15);
    straight(rem > 0 ? sp : -sp);
    return false;
  }
  void enter(Mode m) { mode = m; s = 0; turned = 0; holdTh = th; step = 0; stepAt = now; }
  void next() { step++; stepAt = now; s = 0; }
  bool waited(float ms) const { return now - stepAt >= (uint32_t)ms; }
  void halt(const char *why) { set(0, 0); v = w = 0; mode = M_IDLE; msg = why; }

  // ---- line PID
  float integ = 0, prevPos = 0, dFilt = 0;
  bool fresh = true;
  float wideD = 0, lostD = 0;
  void follow(const char *why) {
    enter(M_FOLLOW);
    msg = why;
    fresh = true;
    integ = dFilt = wideD = lostD = 0;
    snapD = 0;
  }
  void steer(float speed) {
    if (fresh) { prevPos = pos; fresh = false; }
    dFilt += 0.3f * ((pos - prevPos) / dt - dFilt);
    prevPos = pos;
    integ = ki > 0 ? clampF(integ + pos * dt, -100 / ki, 100 / ki) : 0;
    float sp = speed * (1 - slow * fminf(1, fabsf(pos) / (3 * irPitch)));
    // the sensors sit irAxle ahead, so turning by w moves them sideways by w * irAxle
    set(sp, clampF(-(kp * pos + ki * integ + kd * dFilt) / irAxle, -4, 4));
  }

  // On a straight line that is nearly at 0/90/180/270, pull the heading to that angle.
  // thBias (rad per mm) learns the small wheel size difference, so curves benefit too.
  float snapD = 0, posLp = 0, bendLp = 0, thBias = 0;
  void snapHeading() {
    if (ds <= 0) return;
    float k = fminf(1, ds / 25);
    posLp += k * (fabsf(pos) - posLp);
    bendLp += k * (dth / ds - bendLp);
    // a real curve bends far more than wheel mismatch does (30 deg per metre = 2 m radius)
    if (snap90 < 0.5f || posLp > 7 || fabsf(bendLp) > 0.03f * DEG) { snapD = 0; return; }
    snapD += ds;
    if (snapD < 60) return;
    float err = wrapA(roundf(th / (PI_F / 2)) * (PI_F / 2) - th);
    if (fabsf(err) > 10 * DEG) return;
    th = wrapA(th + 0.02f * err * ds);
    thBias = clampF(thBias + 0.0001f * err * ds, -0.025f * DEG, 0.025f * DEG);
  }

  // ---- map building
  int curNode = -1, curExit = -1;
  float sinceFix = 0;  // mm driven since the position was last known well

  static int findExit(const Node &n, float dir, float tol) {
    int best = -1;
    for (int i = 0; i < n.n; i++) {
      float d = fabsf(wrapA(n.e[i].dir - dir));
      if (d < tol) { tol = d; best = i; }
    }
    return best;
  }
  static bool isSquare(NodeType t) { return t == N_SQUARE || t == N_BOX || t == N_START; }

  // Arrived at (nx, ny). dirs = exits seen, without the one we came from.
  int arrive(NodeType type, float nx, float ny, const float *dirs, int nd) {
    float back = wrapA(th + PI_F);
    int idx = -1;
    // position drift grows with distance, so search wider after a long drive
    float best = isSquare(type) ? 150 : mergeMm + fminf(0.04f * sinceFix, 100);
    for (int i = 0; i < nNodes; i++) {
      Node &k = node[i];
      if (isSquare(type) ? !isSquare(k.type) : k.type != type) continue;
      float d = hypotf(k.x - nx, k.y - ny);
      if (curNode >= 0 && node[curNode].e[curExit].to == i && d < 300) d *= 0.4f;  // we expect this one
      if (d >= best) continue;
      bool same = true;  // a known junction must have the same exits
      if (type == N_JUNCTION) {
        same = k.n == nd + 1 && findExit(k, back, 40 * DEG) >= 0;
        for (int j = 0; j < nd; j++) same &= findExit(k, dirs[j], 40 * DEG) >= 0;
      }
      if (same) { best = d; idx = i; }
    }
    if (idx >= 0) {  // been here before: remove the position drift
      if (type == N_JUNCTION) { x += node[idx].x - nx; y += node[idx].y - ny; sinceFix = 0; }
    } else {
      if (nNodes >= MAX_NODES) return -1;
      idx = nNodes;
      Node &k = node[idx];
      k.type = type; k.x = nx; k.y = ny; k.n = 0;
      for (int j = 0; j < nd; j++) k.e[k.n++] = {wrapA(dirs[j]), -1, 0, false};
      nNodes = nNodes + 1;
    }
    Node &k = node[idx];
    int b = findExit(k, back, 40 * DEG);
    if (b < 0 && k.n < 6) { b = k.n; k.e[k.n++] = {back, -1, 0, false}; }
    if (b >= 0) {
      if (k.e[b].used < 250) k.e[b].used++;
      k.e[b].dead = false;
      if (curNode >= 0) {
        k.e[b].to = curNode;
        node[curNode].e[curExit].to = idx;
      }
    }
    curNode = idx;
    curExit = b < 0 ? 0 : b;
    return idx;
  }

  int untried(int n) const {  // straight first, then left, then right
    int best = -1;
    float bestScore = 1e9f;
    for (int i = 0; i < node[n].n; i++) {
      const Exit &e = node[n].e[i];
      if (e.used || e.dead) continue;
      float d = wrapA(e.dir - th);
      float score = fabsf(d) < 30 * DEG ? 0 : d > 0 ? d : 10 - d;
      if (score < bestScore) { bestScore = score; best = i; }
    }
    return best;
  }

  // First exit of the shortest known way from n to the drop square (or an untried exit).
  int route(int n, bool toDrop) const {
    int8_t from[MAX_NODES];
    uint8_t queue[MAX_NODES];
    memset(from, -1, sizeof(from));
    int head = 0, tail = 0;
    from[n] = 100;
    queue[tail++] = n;
    while (head < tail) {
      int k = queue[head++];
      if (k != n && (toDrop ? k == dropNode : untried(k) >= 0)) return from[k];
      for (int i = 0; i < node[k].n; i++) {
        int t = node[k].e[i].to;
        if (t < 0 || node[k].e[i].dead || from[t] != -1) continue;
        from[t] = k == n ? i : from[k];
        queue[tail++] = t;
      }
    }
    return -1;
  }

  // Choose the way on from the node we are at. advance = mm until the axle is on it.
  float advance = 0;
  void decide(float adv) {
    Node &k = node[curNode];
    int cameBy = curExit, e = -1;
    if (carrying && dropNode >= 0) e = route(curNode, true);
    if (e < 0) e = untried(curNode);
    if (e < 0) e = route(curNode, false);
    if (e < 0) {  // everything known is explored: use the least driven way
      int least = 1000;
      for (int i = 0; i < k.n; i++) {
        int u = k.e[i].used + (i == cameBy ? 300 : 0);
        if (!k.e[i].dead && u < least) { least = u; e = i; }
      }
    }
    if (e < 0) { halt("Stopped: no way on"); return; }
    if (k.e[e].used < 250) k.e[e].used++;
    curExit = e;
    float d = wrapA(k.e[e].dir - th);
    if (fabsf(d) < 25 * DEG) { follow("Straight on"); return; }
    advance = adv;
    enter(M_ADVANCE);
    msg = fabsf(d) > 150 * DEG ? "Turning back" : d > 0 ? "Turning left" : "Turning right";
  }

  // ---- junction check
  float bd[7], bs[7], sqRun = 0, lastWide = 0, aheadD = 0;
  void startCreep() {
    enter(M_CREEP);
    memset(bd, 0, sizeof(bd));
    memset(bs, 0, sizeof(bs));
    sqRun = lastWide = aheadD = 0;
    msg = "Checking junction";
  }

  void creep() {
    straight(creepSpd);
    for (int i = 0; i < 7; i++) if (on[i]) { bd[i] += ds; bs[i] += ds * s; }
    sqRun = middle5() >= 4 ? sqRun + ds : 0;
    if (sqRun >= sqMm) { atSquare(); return; }
    if (wide() || on[0] || on[6]) { lastWide = s; aheadD = 0; }
    else if (s - lastWide > 20 && count) aheadD += ds;
    if (s - lastWide < 45 && s < 220) return;

    bool ahead = aheadD > 12;
    float dirs[3], jSum = 0;
    int nd = 0, sides = 0;
    if (ahead) dirs[nd++] = th;
    for (int side = 0; side < 2; side++) {
      int o = side ? 6 : 0, in = side ? 5 : 1;  // outer and next sensor
      if (bd[o] < 12) continue;
      // the branch crosses these two sensors at slightly different times: that gives its angle
      float c = bs[o] / bd[o], a = 90 * DEG, j = c;
      if (bd[in] > 12 && bd[in] < 1.6f * bd[o]) {
        float d = clampF(c - bs[in] / bd[in], -1.7f * irPitch, 1.7f * irPitch);
        a = atan2f(irPitch, d);
        j = c - 3 * d;
      }
      dirs[nd++] = side ? th - a : th + a;
      jSum += j;
      sides++;
    }
    if (!sides) {
      if (ahead) follow("Following line");
      else enter(M_GAP);
      return;
    }
    float j = clampF(jSum / sides, -60, s);
    float f = irAxle - (s - j);  // the junction is this far ahead of the axle
    if (arrive(N_JUNCTION, x + f * cosf(th), y + f * sinf(th), dirs, nd) < 0) { halt("Stopped: map full"); return; }
    decide(f);
  }

  void atSquare() {
    float f = irAxle - sqRun + 35;
    int k = arrive(N_SQUARE, x + f * cosf(th), y + f * sinf(th), nullptr, 0);
    if (k < 0) { halt("Stopped: map full"); return; }
    if (node[k].type == N_SQUARE) {
      dropNode = k;
      if (carrying) { enter(M_DROP); msg = "Drop square found"; return; }
    }
    decide(0);  // start, pickup, or an empty square remembered for later
  }

  // ---- pick and place
  int seen = 0;
  float boxDist = 0, forward = 0;

  void pick() {
    switch (step) {
      case 0:  // stand still and measure
        set(0, 0);
        if (waited(300)) {
          if (boxDist > pickTof + 40) { seen = 0; follow("Nothing there: going on"); return; }
          forward = boxDist - grabTof;
          armDown = true;
          msg = "Lowering gripper";
          next();
        }
        break;
      case 1: if (waited(servoMs)) { jawOpen = true; msg = "Opening gripper"; next(); } break;
      case 2: if (waited(servoMs)) { holdTh = th; msg = "Moving to box"; next(); } break;
      case 3:
        if (forward - s <= 1) { set(0, 0); jawOpen = false; msg = "Gripping"; next(); }
        else if (count && !wide()) { steer(creepSpd); holdTh = th; }
        else straight(creepSpd);
        break;
      case 4: if (waited(servoMs)) { armDown = false; msg = "Lifting"; next(); } break;
      case 5: if (waited(servoMs)) { holdTh = th; sqRun = 0; msg = "Checking for square"; next(); } break;
      case 6:  // the box hid the square: look for it now
        straight(creepSpd);
        sqRun = middle5() >= 4 ? sqRun + ds : 0;
        if (sqRun >= sqMm || s > confMm) {
          if (sqRun < sqMm && needSq > 0.5f) { halt("Stopped: no square under box"); return; }
          float f = irAxle - sqRun + 35;
          int k = arrive(N_BOX, x + f * cosf(th), y + f * sinf(th), nullptr, 0);
          if (k < 0) { halt("Stopped: map full"); return; }
          node[k].type = N_BOX;
          if (dropNode == k) dropNode = -1;
          carrying = true;
          decide(0);
        }
        break;
    }
  }

  void drop() {
    switch (step) {
      case 0: set(0, 0); if (waited(300)) { holdTh = th; next(); } break;
      case 1: if (driveTo(-dropBack, creepSpd)) { armDown = true; msg = "Lowering box"; next(); } break;
      case 2: if (waited(servoMs)) { jawOpen = true; msg = "Releasing"; next(); } break;
      case 3: if (waited(servoMs)) { carrying = false; holdTh = th; next(); } break;
      case 4: if (driveTo(-dropClear, creepSpd)) { armDown = false; jawOpen = false; next(); } break;
      case 5: if (waited(servoMs)) { finished = true; halt("Box delivered"); } break;
    }
  }

  // ---- main step
  void begin() {
    x = y = th = pos = 0;
    posLp = bendLp = 0;  // thBias is kept: the wheels are the same
    nTrail = 0;
    nNodes = 0;
    runId = runId + 1;
    curNode = curExit = dropNode = -1;
    carrying = finished = armDown = jawOpen = false;
    seen = 0;
    v = w = 0;
    lastPt = -1e9f;
    sinceFix = 0;
    trailD = 0;
    node[0] = {N_START, 0, 0, 1, {{0, -1, 1, false}}};
    nNodes = 1;
    curNode = curExit = 0;
    enter(M_LEAVE);
    msg = "Leaving start";
  }

  float testGoal = 0;
  void test(bool spin) {  // spin = 5 turns on the spot, otherwise drive 1 m
    enter(M_TEST);
    step = spin;
    testGoal = spin ? 10 * PI_F : 1000;
    msg = spin ? "Turning 5 times" : "Driving 1 m";
  }

  float lastPt = 0, lastPtTh = 0, trailD = 0;
  void record() {
    trailD += fabsf(ds);
    if (nTrail >= MAX_TRAIL || (trailD - lastPt < 10 && fabsf(wrapA(th - lastPtTh)) < 6 * DEG)) return;
    lastPt = trailD;
    lastPtTh = th;
    uint8_t m = 0;
    for (int i = 0; i < 7; i++) m |= on[i] << i;
    trail[nTrail] = {(int16_t)lroundf(clampF(x, -32000, 32000)), (int16_t)lroundf(clampF(y, -32000, 32000)),
                     (int16_t)lroundf(th / DEG * 10), m, (uint8_t)(carrying ? 1 : 0)};
    nTrail = nTrail + 1;
  }

  // dL, dR: wheel travel in mm since the last call. front: ToF in mm, or -1.
  // newFront: true only when front is a new reading.
  void tick(const int *norm, float dL, float dR, float front, bool newFront, float dtS, uint32_t ms) {
    dt = dtS;
    now = ms;
    ds = (dL + dR) / 2;
    dth = (dR - dL) / track + thBias * ds;
    x += ds * cosf(th + dth / 2);
    y += ds * sinf(th + dth / 2);
    th = wrapA(th + dth);
    s += ds;
    sinceFix += fabsf(ds);
    turned += dth;
    look(norm);
    if (mode == M_IDLE) { v = w = 0; return; }
    if (mode != M_TEST) record();
    if (newFront) {
      if (front > 0) boxDist = front;
      seen = front > 0 && front < pickTof ? seen + 1 : 0;
      if (front <= 0) boxDist = 9999;
    }

    switch (mode) {
      case M_LEAVE:
        straight(creepSpd);
        lostD = count >= 1 && !wide() && fabsf(pos) < 2 * irPitch ? lostD + ds : 0;
        if (lostD > 25) follow("Following line");
        else if (s > 500) halt("Stopped: no line at start");
        if (step == 0) { lostD = 0; step = 1; }
        break;

      case M_FOLLOW:
        if (!carrying && seen >= 4 && count && !wide() && fabsf(pos) < 2 * irPitch) {
          enter(M_PICK);
          set(0, 0);
          msg = "Box seen";
          break;
        }
        if (!count) {
          lostD += fabsf(ds);
          straight(creepSpd);
          if (lostD > 4) {
            if (fabsf(pos) > 1.7f * irPitch) { enter(M_RECOVER); msg = "Searching for line"; }
            else { enter(M_GAP); msg = "Line ended: looking ahead"; }
          }
          break;
        }
        lostD = 0;
        if (wide()) {
          wideD += ds;
          straight(creepSpd);
          if (wideD > 3) startCreep();
          break;
        }
        wideD = 0;
        holdTh = th;
        steer(baseSpd);
        snapHeading();
        break;

      case M_CREEP: creep(); break;

      case M_ADVANCE:
        if (step == 0) {
          if (!driveTo(advance, creepSpd)) break;
          next();
        }
        set(0, 0);
        if (waited(80)) enter(M_TURN);
        break;

      case M_TURN: {
        float d = wrapA(node[curNode].e[curExit].dir - th);
        if (step == 0) {
          turnDir = d > 0 ? 1 : -1;
          turnGoal = fabsf(d);
          step = 1;
        }
        float rem = turnGoal - turnDir * turned;  // goes negative after passing the exit
        if (rem < 35 * DEG && count && !wide() && fabsf(pos) < 0.9f * irPitch) { set(0, 0); w = 0; follow("Following line"); break; }
        if (rem < -45 * DEG) {  // no line there: forget this exit and choose again
          node[curNode].e[curExit].dead = true;
          decide(0);
          break;
        }
        float full = turnSpd / (track / 2);
        set(0, turnDir * (rem < 50 * DEG ? 0.5f * full : full));
        break;
      }

      case M_GAP:
        straight(creepSpd);
        lostD = count ? lostD + ds : 0;
        if (step == 0) { lostD = 0; step = 1; }
        if (lostD > 3) { follow("Following line"); break; }
        if (s > gapMm && !count) {
          float f = irAxle - s;
          if (arrive(N_END, x + f * cosf(th), y + f * sinf(th), nullptr, 0) < 0) { halt("Stopped: map full"); break; }
          decide(0);
        }
        break;

      case M_RECOVER:  // the line left on one side: turn that way, then the other
        if (step == 0) { turnDir = pos > 0 ? -1 : 1; step = 1; }
        if (count && fabsf(pos) < 1.2f * irPitch) { set(0, 0); w = 0; follow("Following line"); break; }
        if (step == 1 && turnDir * turned > 110 * DEG) { turnDir = -turnDir; turned = 0; step = 2; }
        if (step == 2 && turnDir * turned > 230 * DEG) { halt("Stopped: line lost"); break; }
        set(0, turnDir * 0.6f * turnSpd / (track / 2));
        break;

      case M_PICK: pick(); break;
      case M_DROP: drop(); break;

      case M_TEST:
        if (step == 0) { if (driveTo(testGoal, 150)) halt("Drove 1 m by encoders"); }
        else if (turned >= testGoal) halt("Did 5 turns by encoders");
        else set(0, fminf(turnSpd / (track / 2), 0.5f + 2 * (testGoal - turned)));
        break;
      default: break;
    }

    if (mode == M_IDLE) return;
    float dv = accel * dt, dw = 8 * accel / track * dt;
    v += clampF(wantV - v, -1.5f * dv, dv);
    w += clampF(wantW - w, -dw, dw);
  }
  int turnDir = 1;
  float turnGoal = 0;
};
