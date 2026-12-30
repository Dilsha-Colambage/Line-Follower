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
  uint8_t read = 0;  // 0 = measured by a full turn, 1 = clean 90 degrees seen while creeping, 2 = rough angle seen while creeping
};
struct Node {
  NodeType type;
  float x, y;
  uint8_t n;
  Exit e[6];
  bool tested = false;  // line end: already tried as the way into the maze
  bool maze = false;    // line end: walls seen on both sides
};
// th10 = 0.1 degrees. flags: 1 = carrying the box, 2 = turning on the spot
struct Trail { int16_t x, y, th10; uint8_t mask, flags; };

const int MAX_NODES = 60;
const int MAX_TRAIL = 3000;  // one point per cm: 30 m

enum Mode : uint8_t { M_IDLE, M_LEAVE, M_FOLLOW, M_CREEP, M_ADVANCE, M_SCAN, M_TURN, M_VERIFY, M_GAP, M_RECOVER, M_PICK, M_DROP, M_TEST, M_ENTER, M_MAZE, M_FINISH };
// Full run: line and box -> way to the maze -> maze and line to the finish
enum Stage : uint8_t { S_BOX, S_TOMAZE, S_FINAL };
const char *const MODE_NAME[] = {"IDLE", "LEAVING START", "FOLLOWING", "CHECKING JUNCTION", "TO JUNCTION", "LOOKING AROUND", "TURNING", "CHECKING EXIT",
                                 "CROSSING GAP", "SEARCHING", "PICKING UP", "PLACING", "TEST MOVE",
                                 "LOOKING FOR MAZE", "MAZE", "TO THE FINISH"};

struct Brain {
  // outputs
  float v = 0, w = 0;                       // wanted speed mm/s and turn rate rad/s
  bool armDown = false, jawOpen = false;
  Mode mode = M_IDLE;
  const char *msg = "Ready";
  bool carrying = false, finished = false;
  bool full = false;           // go on to the maze and the finish after placing the box
  Stage stage = S_BOX;
  float sideL = -1, sideR = -1;  // side ToF in mm, -1 = nothing in range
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
  float linePos = 0;                 // position of the last normal line
  float comeTh = 0;                  // heading before the junction
  int trailAtWide = 0;
  void follow(const char *why) {
    enter(M_FOLLOW);
    msg = why;
    fresh = true;
    integ = dFilt = wideD = lostD = 0;
    snapD = 0;
    nLine = 0;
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

  // On a straight line the heading must not change, whatever the line's angle. Any steady
  // change is the small wheel size difference: thBias (rad per mm) learns it.
  // If the line is also within 3 degrees of 0/90/180/270, pull the heading to that angle.
  float snapD = 0, posLp = 0, bendLp = 0, thBias = 0;
  void snapHeading() {
    if (ds <= 0) return;
    float k = fminf(1, ds / 25);
    posLp += k * (fabsf(pos) - posLp);
    bendLp += k * (dth / ds - bendLp);
    // a real curve bends far more than wheel mismatch does (30 deg per metre = 2 m radius)
    if (posLp > 7 || fabsf(bendLp) > 0.03f * DEG) { snapD = 0; return; }
    snapD += ds;
    if (snapD < 80) return;
    thBias = clampF(thBias - 0.004f * dth, -0.025f * DEG, 0.025f * DEG);
    float err = wrapA(roundf(th / (PI_F / 2)) * (PI_F / 2) - th);
    if (snap90 > 0.5f && fabsf(err) < 3 * DEG) th = wrapA(th + 0.01f * err * ds);
  }

  // ---- direction of the line itself, from the last 90 mm (the robot's heading wobbles more)
  static const int MAX_LINE = 12;
  float lineX[MAX_LINE], lineY[MAX_LINE], lineD = 0;
  int nLine = 0;
  void lineAdd() {
    lineD += ds;
    if (nLine && lineD < 8) return;
    lineD = 0;
    int i = nLine++ % MAX_LINE;
    lineX[i] = x + irAxle * cosf(th) + pos * sinf(th);
    lineY[i] = y + irAxle * sinf(th) - pos * cosf(th);
  }
  float lineTh() const {
    if (nLine < 8) return th;
    int n = nLine < MAX_LINE ? nLine : MAX_LINE, z = nLine - 1, a = z - n + 1, m = (a + z) / 2;
    float ax = lineX[a % MAX_LINE], ay = lineY[a % MAX_LINE];
    float dx = lineX[z % MAX_LINE] - ax, dy = lineY[z % MAX_LINE] - ay, len = hypotf(dx, dy);
    if (len < 45) return th;
    float bow = ((lineX[m % MAX_LINE] - ax) * dy - (lineY[m % MAX_LINE] - ay) * dx) / len;
    float d = atan2f(dy, dx);
    return fabsf(bow) > 3 || fabsf(wrapA(d - th)) > 20 * DEG ? th : d;  // a curve: no single direction
  }

  // ---- map building
  int curNode = -1, curExit = -1;
  float arrTh = 0;     // direction we arrived in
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

  // Squares and line ends have one way in. If that is known and we came another way,
  // this is a different place, however close it looks on the map.
  bool reachable(int i) const {
    int from = node[i].e[0].to;
    if (from < 0 || curNode < 0) return true;
    if (from == curNode) return node[curNode].e[curExit].to == i || node[curNode].e[curExit].to < 0;
    return hypotf(node[from].x - node[curNode].x, node[from].y - node[curNode].y) < 130;  // same junction stored twice
  }

  // Known node at (nx, ny) with the same exits, or -1.
  int findNode(NodeType type, float nx, float ny, float back, const float *dirs, int nd) const {
    int idx = -1;
    // position drift grows with distance, so search wider after a long drive
    float best = isSquare(type) ? 150 : mergeMm + fminf(0.06f * sinceFix, 150);
    for (int i = 0; i < nNodes; i++) {
      const Node &k = node[i];
      if (type != N_JUNCTION && !reachable(i)) continue;
      if (isSquare(type) ? !isSquare(k.type) : k.type != type) continue;
      float d = hypotf(k.x - nx, k.y - ny);
      if (curNode >= 0 && node[curNode].e[curExit].to == i && d < 300) d *= 0.4f;  // we expect this one
      if (k.type == N_START && isSquare(type)) d *= 0.6f;  // never take the start for the drop square
      if (d >= best) continue;
      bool same = true;  // a known junction must have the same exits
      if (type == N_JUNCTION) {
        same = k.n == nd + 1 && findExit(k, back, 40 * DEG) >= 0;
        for (int j = 0; j < nd; j++) same &= findExit(k, dirs[j], 40 * DEG) >= 0;
      }
      if (same) { best = d; idx = i; }
    }
    return idx;
  }

  // Arrived at (nx, ny). dirs = exits seen, without the one we came from.
  int arrive(NodeType type, float nx, float ny, float back, const float *dirs, int nd) {
    arrTh = wrapA(back + PI_F);
    int idx = findNode(type, nx, ny, back, dirs, nd);
    if (idx >= 0) {  // been here before: remove the position drift
      if (type == N_JUNCTION) {  // the exits show how far the heading has drifted
        const Node &k = node[idx];
        float sum = 0;
        for (int j = -1; j < nd; j++) {
          float d = j < 0 ? back : dirs[j];
          int e = findExit(k, d, 40 * DEG);
          sum += e < 0 ? 0 : wrapA(k.e[e].dir - d);
        }
        float fix = sum / (nd + 1);
        th = wrapA(th + fix);
        back = wrapA(back + fix);
        arrTh = wrapA(arrTh + fix);
      }
      if (type == N_JUNCTION) { x += node[idx].x - nx; y += node[idx].y - ny; sinceFix = 0; }
    } else {
      if (nNodes >= MAX_NODES) return -1;
      idx = nNodes;
      Node &k = node[idx];
      k.type = type; k.x = nx; k.y = ny; k.n = 0; k.tested = k.maze = false;
      for (int j = 0; j < nd; j++) k.e[k.n++] = {wrapA(dirs[j]), -1, 0, false, (uint8_t)(type != N_JUNCTION ? 0 : cleanRead ? 1 : roughRead ? 2 : 0)};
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
        for (int i = 0; i < nBends; i++)
          if (bend[i].b < 0 && bend[i].a == curNode && bend[i].ea == curExit) { bend[i].b = idx; bend[i].eb = b; }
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
      float d = wrapA(e.dir - arrTh);
      float score = fabsf(d) < 30 * DEG ? 0 : d > 0 ? d : 10 - d;
      if (score < bestScore) { bestScore = score; best = i; }
    }
    return best;
  }

  // First exit of the shortest known way from n to the drop square, an untried exit or a line end
  // that may be the maze.
  enum Goal : uint8_t { G_UNTRIED, G_DROP, G_MAZE };
  bool isGoal(int k, Goal g) const {
    return g == G_DROP ? k == dropNode : g == G_MAZE ? node[k].type == N_END && !node[k].tested && (node[k].maze || !mazeKnown()) : untried(k) >= 0;
  }
  bool mazeKnown() const {
    for (int i = 0; i < nNodes; i++) if (node[i].maze && !node[i].tested) return true;
    return false;
  }
  int route(int n, Goal g) const {
    int8_t from[MAX_NODES];
    uint8_t queue[MAX_NODES];
    memset(from, -1, sizeof(from));
    int head = 0, tail = 0;
    from[n] = 100;
    queue[tail++] = n;
    while (head < tail) {
      int k = queue[head++];
      if (k != n && isGoal(k, g)) return from[k];
      for (int i = 0; i < node[k].n; i++) {
        int t = node[k].e[i].to;
        if (t < 0 || node[k].e[i].dead || from[t] != -1) continue;
        from[t] = k == n ? i : from[k];
        queue[tail++] = t;
      }
    }
    return -1;
  }

  // Choose the way on from the node we are at. The axle is on it already.
  void decide() {
    Node &k = node[curNode];
    if (k.type == N_END && endWalls > 15) k.maze = true;
    endWalls = 0;
    int cameBy = curExit, e = -1;
    if (stage == S_TOMAZE) {
      if (isGoal(curNode, G_MAZE)) {  // the line stops here: are there walls ahead?
        k.tested = true;
        enter(M_ENTER);
        msg = "Line end: looking for walls";
        return;
      }
      e = route(curNode, G_MAZE);
    }
    if (carrying && dropNode >= 0) e = route(curNode, G_DROP);
    if (e < 0) e = untried(curNode);
    if (e < 0) e = route(curNode, G_UNTRIED);
    if (e < 0) {  // nothing left: give exits that seemed to be missing another chance
      for (int i = 0; i < nNodes; i++)
        for (int j = 0; j < node[i].n; j++)
          if (node[i].e[j].dead) { node[i].e[j].dead = false; node[i].e[j].used = 0; }
      e = untried(curNode);
      if (e < 0) e = route(curNode, G_UNTRIED);
    }
    if (e < 0) {  // everything known is explored: use the least driven way
      int least = 1000;
      for (int i = 0; i < k.n; i++) {
        int u = k.e[i].used + (i == cameBy ? 300 : 0);
        if (!k.e[i].dead && u < least) { least = u; e = i; }
      }
    }
    if (e < 0) { halt("Stopped: no way on"); return; }
    atBend = false;
    checkExit = k.type == N_JUNCTION && !k.e[e].used && k.e[e].read != 1;
    learnDir = k.type == N_JUNCTION && !k.e[e].used && k.e[e].read && fabsf(wrapA(k.e[e].dir - arrTh)) > 30 * DEG;
    isBend = false;
    cameByExit = cameBy;
    if (k.e[e].used < 250) k.e[e].used++;
    curExit = e;
    float d = wrapA(k.e[e].dir - arrTh);
    // Keep this tight: near a square, another line can be only 45 degrees away from ours.
    turnTo(k.e[e].dir, isSquare(k.type) ? 12 : learnDir && k.e[e].read == 2 ? 30 : 15, fabsf(d) < 30 * DEG ? "Straight on"
           : fabsf(d) > 150 * DEG ? "Turning back" : d > 0 ? "Turning left" : "Turning right");
  }

  // After turning round, the sensors may already be past a junction we know. Go to it by map.
  void nearNode() {
    int t = node[curNode].e[curExit].to;
    if (t < 0 || !isSquare(node[curNode].type) || node[t].type != N_JUNCTION) return;
    float dx = node[t].x - x, dy = node[t].y - y, d = hypotf(dx, dy);
    if (d > irAxle + 35 || fabsf(wrapA(atan2f(dy, dx) - th)) > 40 * DEG) return;
    comeTh = th;
    trailAtWide = nTrail - 1;
    jx = node[t].x;
    jy = node[t].y;
    cleanRead = roughRead = goesOn = haveRead = false;
    backKnown = true;  // we come from the square
    backHint = atan2f(node[curNode].y - jy, node[curNode].x - jx);
    enter(M_ADVANCE);
    msg = "Known junction close by";
  }

  // First time into an exit: back up while facing it. A real exit is black all the way to
  // the junction; a neighbouring line that only came close is not.
  bool checkExit = false, isBend = false, learnDir = false;
  float backDir = 0, blackD = 0;
  void verify() {
    const float D = 60;
    if (step == 0) { blackD = 0; next(); }
    if (step == 1) {
      if (on[1] || on[2] || on[3] || on[4] || on[5]) blackD += fabsf(ds);
      if (driveTo(-D, creepSpd)) next();
    } else if (step == 2 && driveTo(D, creepSpd)) {
      if (blackD > 0.75f * D) {
        if (isBend) addBend();
        follow("Following line");
        return;
      }
      if (isBend) {  // the only way on was not real: this is a line end
        if (arrive(N_END, jx, jy, backDir, nullptr, 0) < 0) { halt("Stopped: map full"); return; }
      } else {
        node[curNode].e[curExit].dead = true;
        curExit = cameByExit;
      }
      decide();
    }
  }
  int cameByExit = 0;

  float turnDirTo = 0, turnTol = 0;
  void turnTo(float dir, float tolDeg, const char *why) {
    enter(M_TURN);
    turnDirTo = dir;
    turnTol = tolDeg * DEG;
    msg = why;
  }

  // ---- junction check
  // Something wider than a line was seen. It may be a junction, a corner or just a tight
  // curve under the sensors at an angle. Creep on to find its centre, put the axle there,
  // then turn round once: the sensors sweep a circle and every real exit shows up as black.
  float sqRun = 0, wideFrom = 0, wideTo = 0, lastMid = 0, lastPos = 0, midPos = 0, clearD = 0, lostRun = 0;
  float jx = 0, jy = 0;
  bool looked = false;  // already looked again from a known junction close by
  bool backKnown = false;
  float backHint = 0;
  float wideX = 0, wideY = 0, midX = 0, midY = 0, creepTh = 0;
  bool cleanRead = false, roughRead = false, goesOn = false;
  bool haveRead = false;  // creeping gave a full picture of this place
  float sideAng[2] = {0, 0};  // angle of the left and right branch from straight on
  uint8_t cleanSides = 0;  // 1 = left, 2 = right
  float blackFrom7[7], blackTo[7], blackLen[7], aheadL = 0;
  bool isClear() const { return count && groups == 1 && maxRun <= 3 && fabsf(pos) < 1.6f * irPitch; }

  void startCreep() {
    float h = holdTh;  // direction of the line
    looked = backKnown = cleanRead = roughRead = goesOn = haveRead = false;
    enter(M_CREEP);
    holdTh = creepTh = h;
    endWalls = 0;
    sqRun = wideFrom = wideTo = lastMid = clearD = lostRun = 0;
    midPos = clampF(linePos, -20, 20);
    for (int i = 0; i < 7; i++) blackFrom7[i] = blackTo[i] = blackLen[i] = 0;
    wideX = midX = x + irAxle * cosf(th);
    wideY = midY = y + irAxle * sinf(th);
    wideX += midPos * sinf(th);
    wideY -= midPos * cosf(th);
    wideX1 = wideX;
    wideY1 = wideY;
    msg = "Checking junction";
  }
  float wideX1 = 0, wideY1 = 0;

  void goTo(float gx, float gy) {
    jx = gx;
    jy = gy;
    enter(M_ADVANCE);
    msg = "Moving onto it";
  }
  // Junction centre = the point that was under the sensors at creep distance c.
  void goToPoint(float c, float lateral) {
    float f = irAxle - (s - c);
    goTo(x + f * cosf(th) + lateral * sinf(th), y + f * sinf(th) - lateral * cosf(th));
  }

  // Did the sensors show only clean right-angle branches? The two outer sensors of a side
  // must have crossed one line at (nearly) the same moment. Anything else: false.
  void readSides(bool ahead) {
    cleanSides = 0;
    cleanRead = false;
    for (int side = 0; side < 2; side++) {
      int o = side ? 6 : 0, m = side ? 5 : 1;  // outer, next to it
      if (blackLen[o] < 2 && blackLen[m] < 10) continue;  // no branch on this side
      if (blackLen[o] < 16 || blackLen[m] < 16 || blackLen[o] > 48 || blackLen[m] > 48) return;
      if (fabsf(blackTo[o] - blackTo[m]) > 6) return;  // slanted
      cleanSides |= side + 1;
    }
    if (cleanSides == 3 && fabsf(blackTo[0] - blackTo[6]) > 14) return;
    cleanRead = cleanSides != 0;
    goesOn = cleanRead && ahead;
  }
  // Not clean right angles: take every side whose outer sensor saw black. The branch reaches the
  // outer sensor earlier or later than the one next to it, and that gives its angle.
  void readRough(bool ahead) {
    cleanSides = 0;
    for (int side = 0; side < 2; side++) {
      int o = side ? 6 : 0, m = side ? 5 : 1;
      if (blackLen[o] < 6) continue;
      float late = (blackFrom7[o] + blackTo[o] - blackFrom7[m] - blackTo[m]) / 2;
      sideAng[side] = clampF(atan2f(irPitch, late), 35 * DEG, 145 * DEG);
      cleanSides |= side + 1;
    }
    roughRead = true;
    goesOn = ahead;
  }
  void judgeClean() {
    if (cleanRead) sideAng[0] = sideAng[1] = PI_F / 2;
    // The line runs straight through, so its direction has not changed: any difference is drift.
    if (goesOn && isClear()) th = wrapA(creepTh + atan2f(pos, irAxle));
    float d[4];
    int n = 0;
    d[n++] = wrapA(creepTh + PI_F);
    if (goesOn) d[n++] = creepTh;
    if (cleanSides & 1) d[n++] = wrapA(creepTh + sideAng[0]);
    if (cleanSides & 2) d[n++] = wrapA(creepTh - sideAng[1]);
    turnKnown = true;
    backKnown = true;
    backHint = d[0];
    judge(d, n);
  }

  void creep() {
    bool w2 = wide();
    if (isClear() && clearD > 5) {  // the line is plain to see again: follow it
      steer(creepSpd);
      holdTh = th;
    } else {
      straight(creepSpd);
      fresh = true;
    }
    sqRun = middle5() >= 4 ? sqRun + ds : 0;
    if (sqRun >= sqMm) { atSquare(); return; }
    float sx = x + irAxle * cosf(th), sy = y + irAxle * sinf(th);
    for (int i = 0; i < 7; i++) if (on[i]) { if (blackLen[i] <= 0) blackFrom7[i] = s; blackLen[i] += ds; blackTo[i] = s; }
    if (on[2] || on[3] || on[4]) { lastMid = s; midX = sx; midY = sy; }
    if (w2) {
      wideTo = s;
      clearD = 0;
      wideX1 = sx + midPos * sinf(th);
      wideY1 = sy - midPos * cosf(th);
      aheadL = 1e9f;
    } else {
      clearD += ds;
      if (clearD > 5 && aheadL > 1e8f) aheadL = -(sx - wideX) * sinf(creepTh) + (sy - wideY) * cosf(creepTh) - pos;
    }
    lostRun = count ? 0 : lostRun + ds;
    if (lostRun > 12) {  // nothing ahead: centre of the last black
      haveRead = true;
      readSides(false);
      if (!cleanRead) readRough(false);
      if (cleanRead) goTo((wideX + wideX1) / 2, (wideY + wideY1) / 2);
      else goTo(midX - 15 * cosf(th) + midPos * sinf(th), midY - 15 * sinf(th) - midPos * cosf(th));
    } else if ((clearD > 25 && count) || s > 200) {
      float l = -(sx - wideX) * sinf(creepTh) + (sy - wideY) * cosf(creepTh) - pos;
      // the line ahead must run on in the same direction
      if (s <= 200 && isClear() && fabsf(l - aheadL) < 7) readSides(true);
      if (!cleanRead && circle < 0.5f) {
        // the line only curved to one side: no junction at all
        if (!isClear() && !w2) { follow("Following line"); return; }
        readRough(isClear());
        if (!cleanSides) { follow("Following line"); return; }
      }
      haveRead = true;
      goTo((wideX + wideX1) / 2, (wideY + wideY1) / 2);
    }
  }

  void atSquare() {
    float f = irAxle - sqRun + 35;
    int k = arrive(N_SQUARE, x + f * cosf(th), y + f * sinf(th), wrapA(th + PI_F), nullptr, 0);
    if (k < 0) { halt("Stopped: map full"); return; }
    if (node[k].type == N_SQUARE) {
      dropNode = k;
      if (carrying) { enter(M_DROP); msg = "Drop square found"; return; }
    }
    decide();  // start, pickup, or an empty square remembered for later
  }

  // ---- look around: one full turn with the axle on the junction
  static const int MAX_SEEN = 12;
  float seenAt[MAX_SEEN], scanTh = 0, scanFrom = 0, blackFrom = 0, trackFix = 1;
  int nSeen = 0;
  bool turnKnown = false;  // the last look around measured its own slip
  bool wasOn = false;
  float lastWidth = 0;  // for the simulator's log
  void scan() {
    float full = turnSpd / (track / 2);
    set(0, 0.8f * full);
    bool b = on[3];
    if (step == 0) { cleanRead = roughRead = false; nSeen = 0; scanTh = th; scanFrom = 0; wasOn = b; step = b ? 1 : 2; }
    if (step == 1) {  // started on a line: count it at the end of the turn instead
      if (!b) { scanFrom = turned; wasOn = false; step = 2; }
      else if (turned > 100 * DEG) { halt("Stopped: black all around"); return; }
      return;
    }
    if (b && !wasOn) blackFrom = turned;
    if (!b && wasOn && nSeen < MAX_SEEN) {
      float width = (turned - blackFrom) / DEG;
      if (width > 3) lastWidth = width;
      // An exit is 14 to 25 degrees wide. Much wider = another line passing by alongside.
      if (width > 3 && width < 34) seenAt[nSeen++] = (turned + blackFrom) / 2;
    }
    wasOn = b;
    // Turn on until the first exit comes round again. That is exactly one real turn, however
    // much the wheels slipped, so all angles can be scaled to fit.
    float end = 2 * PI_F + (nSeen ? seenAt[0] : scanFrom) + 25 * DEG;
    if (nSeen > 1 && seenAt[nSeen - 1] - seenAt[0] < 2 * PI_F - 25 * DEG) end += 20 * DEG;  // not come round yet
    if (b ? turned < end + 1 : turned < end) return;
    set(0, 0);
    w = 0;

    int n = nSeen;  // different exits
    float scale = 1, best = 42 * DEG;
    for (int i = 1; i < nSeen; i++) {
      float d = seenAt[i] - seenAt[0] - 2 * PI_F;
      if (fabsf(d) < fabsf(best)) { best = d; n = i; }
    }
    turnKnown = n < nSeen;
    if (turnKnown) {
      float ratio = 1 + best / (2 * PI_F);
      scale = 1 / ratio;
      trackFix = clampF(trackFix * (1 + 0.3f * (ratio - 1)), 0.93f, 1.07f);  // learn the lasting part
    }
    th = wrapA(scanTh + turned * scale);
    float dirs[MAX_SEEN];
    for (int i = 0; i < n; i++) dirs[i] = wrapA(scanTh + seenAt[i] * scale);
    judge(dirs, n);
  }

  // ---- places we know already need no look around
  // A bend belongs to the line between two junctions: node a, exit ea <-> node b, exit eb.
  struct Bend { float x, y, d1, d2; int8_t a, ea, b, eb; };
  static const int MAX_BENDS = 40;
  Bend bend[MAX_BENDS];
  int nBends = 0, nQuick = 0;
  bool atBend = false;  // the last turn was at a known bend
  float bendOut = 0;
  void addBend() {
    if (nBends < MAX_BENDS) bend[nBends++] = {jx, jy, backDir, bendOut, (int8_t)curNode, (int8_t)curExit, -1, -1};
  }

  // The axle is on (jx, jy). If the map says what is here, go on at once. False = look around.
  bool quick() {
    if (quickJn < 0.5f || looked || curNode < 0) return false;
    int t = node[curNode].e[curExit].to;
    if (t < 0) return false;  // first time along this line
    float tol = 45 + fminf(0.03f * sinceFix, 30), back = cameFrom();
    float dNode = hypotf(node[t].x - jx, node[t].y - jy), dBend = 1e9f;
    int m = -1;
    for (int i = 0; i < nBends; i++) {
      const Bend &q = bend[i];
      if (!(q.a == curNode && q.ea == curExit) && !(q.b == curNode && q.eb == curExit)) continue;
      float d = hypotf(q.x - jx, q.y - jy);
      if (d < dBend) { dBend = d; m = i; }
    }
    if (m >= 0 && dBend < tol && dBend < dNode) {
      const Bend &q = bend[m];
      float e1 = fabsf(wrapA(q.d1 - back)), e2 = fabsf(wrapA(q.d2 - back));
      if (fminf(e1, e2) > 35 * DEG) return false;
      x += q.x - jx;
      y += q.y - jy;
      checkExit = isBend = learnDir = false;
      nQuick++;
      atBend = true;
      turnTo(e1 < e2 ? q.d2 : q.d1, 15, "Known bend");
      return true;
    }
    Node &k = node[t];
    if (dNode > tol || (k.type != N_JUNCTION && k.type != N_END)) return false;
    int b = findExit(k, back, 35 * DEG);
    if (b < 0 || k.e[b].to != curNode) return false;
    nQuick++;
    useNode(t, b);
    return true;
  }
  // We are at node t of the map and came in by its exit b.
  void useNode(int t, int b) {
    Node &k = node[t];
    x += k.x - jx;
    y += k.y - jy;
    sinceFix = 0;
    arrTh = wrapA(k.e[b].dir + PI_F);
    if (k.e[b].used < 250) k.e[b].used++;
    curNode = t;
    curExit = b;
    decide();
  }

  // Direction from the junction to the line we came along, from the recorded trail.
  float cameFrom() const {
    if (backKnown) return backHint;
    for (int i = trailAtWide; i >= 0 && i > trailAtWide - 60; i--) {
      const Trail &t = trail[i];
      if (t.flags & 2) continue;  // while turning, the sensors sweep over other lines too
      int m = 0;
      float sum = 0;
      for (int k = 0; k < 7; k++) if (t.mask >> k & 1) { m++; sum += (3 - k) * irPitch; }
      if (!m || m > 3) continue;
      float a = t.th10 * 0.1f * DEG, l = sum / m;
      float px = t.x + irAxle * cosf(a) - l * sinf(a) - x, py = t.y + irAxle * sinf(a) + l * cosf(a) - y;
      float d = hypotf(px, py);
      if (d > 0.8f * irAxle && d < 1.3f * irAxle) return atan2f(py, px);
    }
    return wrapA(comeTh + PI_F);
  }

  void judge(float *dirs, int n) {
    float back = cameFrom(), best = 75 * DEG;
    int b = -1;
    for (int i = 0; i < n; i++) {
      float d = fabsf(wrapA(dirs[i] - back));
      if (d < best) { best = d; b = i; }
    }
    if (b >= 0) {
      // The line we came along must lie where it was drawn. If not, the wheels slipped in the turn.
      float slip = wrapA(back - dirs[b]);
      if (!turnKnown && fabsf(slip) > 6 * DEG) {
        th = wrapA(th + slip);
        for (int i = 0; i < n; i++) dirs[i] = wrapA(dirs[i] + slip);
      }
      back = dirs[b];
      dirs[b] = dirs[--n];
    }
    backDir = back;
    if (n == 1) {
      checkExit = !cleanRead;
      isBend = true;
      learnDir = cleanRead || roughRead;
      bendOut = dirs[0];
      turnTo(dirs[0], roughRead ? 30 : 15, "Corner or curve");
      return;
    }  // only one way on: not a junction
    if (n == 0 && b < 0) { enter(M_RECOVER); msg = "Searching for line"; return; }
    if (n > 1 && !looked && findNode(N_JUNCTION, jx, jy, back, dirs, n) < 0) {
      // Not known, but right beside one that is: go onto that one and look again.
      int near = -1;
      float d = 130;
      for (int i = 0; i < nNodes; i++) {
        float q = hypotf(node[i].x - jx, node[i].y - jy);
        if (node[i].type == N_JUNCTION && q < d) { d = q; near = i; }
      }
      if (near >= 0 && circle < 0.5f && haveRead) {
        int e = d < 80 ? findExit(node[near], back, 40 * DEG) : -1;
        if (e >= 0) {
          if (curNode >= 0) { node[near].e[e].to = curNode; node[curNode].e[curExit].to = near; }
          useNode(near, e);
          return;
        }
      } else if (near >= 0) {
        float dx = node[near].x - x, dy = node[near].y - y;
        looked = true;
        cleanRead = roughRead = goesOn = false;
        jx = node[near].x;
        jy = node[near].y;
        // face it (or face away and reverse), then drive there
        float a = atan2f(dy, dx);
        enter(M_ADVANCE);
        step = 10;
        holdTh = fabsf(wrapA(a - th)) < PI_F / 2 ? a : wrapA(a + PI_F);
        msg = "Known junction close by";
        return;
      }
    }
    if (arrive(n ? N_JUNCTION : N_END, jx, jy, back, dirs, n) < 0) { halt("Stopped: map full"); return; }
    decide();
  }

  // ---- pick and place
  int seen = 0;
  float boxDist = 0, forward = 0, tofSum = 0;
  int tofN = 0;

  void pick() {
    switch (step) {
      case 0:  // stand still and measure
        set(0, 0);
        if (!waited(150)) tofSum = tofN = 0;
        if (waited(500)) {
          if (tofN) boxDist = tofSum / tofN;  // the mean is much steadier than one reading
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
          int k = arrive(N_BOX, x + f * cosf(th), y + f * sinf(th), wrapA(th + PI_F), nullptr, 0);
          if (k < 0) { halt("Stopped: map full"); return; }
          node[k].type = N_BOX;
          if (dropNode == k) dropNode = -1;
          carrying = true;
          decide();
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
      case 5:
        if (!waited(servoMs)) break;
        if (!full) { finished = true; halt("Box delivered"); break; }
        stage = S_TOMAZE;
        leaveDrop();
        break;
      case 6: {  // straight back (or on) to the junction next to the square
        float f = (jx - x) * cosf(th) + (jy - y) * sinf(th);
        if (fabsf(f) > 2) { straight((f > 0 ? 1 : -1) * fminf(creepSpd, sqrtf(accel * fabsf(f)) + 15)); break; }
        set(0, 0);
        int t = node[curNode].e[curExit].to;
        useNode(t, dropExit);
        break;
      }
    }
  }
  int dropExit = 0;
  // Reversing may have taken the wheels past the junction, so go to it by map before turning.
  void leaveDrop() {
    int t = node[curNode].e[curExit].to;
    bool bends = false;
    for (int i = 0; i < nBends; i++) {
      const Bend &q = bend[i];
      bends |= (q.a == curNode && q.ea == curExit) || (q.b == curNode && q.eb == curExit);
    }
    if (t >= 0 && node[t].type == N_JUNCTION && !bends) {
      float dx = node[t].x - x, dy = node[t].y - y;
      int b = -1;
      for (int i = 0; i < node[t].n; i++) if (node[t].e[i].to == curNode) b = i;
      if (b >= 0 && fabsf(dx * cosf(th) + dy * sinf(th)) < 250 && fabsf(-dx * sinf(th) + dy * cosf(th)) < 60) {
        dropExit = b;
        jx = node[t].x;
        jy = node[t].y;
        holdTh = th;
        msg = "Back to the junction";
        next();
        return;
      }
    }
    decide();
  }

  // ---- after the box: maze and finish
  bool bothWalls() const { return sideL > 0 && sideL < wallSee && sideR > 0 && sideR < wallSee; }
  float endWalls = 0;  // mm driven between two walls while checking a line end
  float wallD = 0, whiteD = 0, clearRun = 0;
  void enterMaze() {
    if (step == 0) { wallD = 0; next(); }
    if (step == 1) {
      straight(creepSpd);
      wallD = bothWalls() ? wallD + ds : 0;
      if (wallD > 20) { node[curNode].maze = true; enter(M_MAZE); msg = "In the maze"; return; }
      if (s > 350) { msg = "No walls here: going back"; next(); }
    } else if (driveTo(-350, creepSpd)) decide();
  }
  // Called when the maze is over. seen = the line is under the sensors.
  void afterMaze(bool lineSeen) {
    stage = S_FINAL;
    if (lineSeen) follow("Line found: to the finish");
    else { enter(M_FINISH); msg = "Looking for the line"; }
  }
  // Last part. On top of the ramp the sensors hang in the air, which looks white or all black.
  // So go straight on: if the line comes back it was the ramp. Black for endMm, or black and
  // then nothing, is the finish square.
  void enterFinish() {
    float h = holdTh;
    enter(M_FINISH);
    holdTh = h;
    msg = "Ramp top or finish?";
  }
  void finish() {
    if (step == 0) { sqRun = whiteD = clearRun = 0; next(); }
    straight(creepSpd);
    clearRun = isClear() ? clearRun + ds : 0;
    whiteD = count ? 0 : whiteD + ds;
    if (middle5() >= 4) sqRun += ds;
    if (clearRun > 12) { follow("Line again"); return; }
    if (sqRun >= endMm || (sqRun > sqMm + 20 && whiteD > 15)) { finished = true; halt("Finished: all tasks done"); }
    else if (whiteD > 400) halt("Stopped: no line after the maze");
  }

  // ---- main step
  void begin() {
    x = y = th = pos = 0;
    posLp = bendLp = 0;  // thBias is kept: the wheels are the same
    nTrail = 0;
    nNodes = 0;
    nBends = nQuick = 0;
    atBend = false;
    runId = runId + 1;
    curNode = curExit = dropNode = -1;
    carrying = finished = armDown = jawOpen = false;
    stage = S_BOX;
    full = false;  // set it after begin()
    seen = 0;
    boxDist = 9999;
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
                     (int16_t)lroundf(th / DEG * 10), m, (uint8_t)((carrying ? 1 : 0) | (mode == M_TURN || mode == M_SCAN || mode == M_RECOVER ? 2 : 0))};
    nTrail = nTrail + 1;
  }

  // dL, dR: wheel travel in mm since the last call. front: ToF in mm, or -1.
  // newFront: true only when front is a new reading.
  void tick(const int *norm, float dL, float dR, float front, bool newFront, float dtS, uint32_t ms) {
    dt = dtS;
    now = ms;
    ds = (dL + dR) / 2;
    dth = (dR - dL) / (track * trackFix) + thBias * ds;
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
      else { tofSum += front; tofN++; }
    }

    switch (mode) {
      case M_LEAVE:
        straight(creepSpd);
        lostD = count >= 1 && !wide() && fabsf(pos) < 2 * irPitch ? lostD + ds : 0;
        if (lostD > 25) {
          node[0].x = x + (irAxle - 60) * cosf(th);  // the square ended just behind the sensors
          node[0].y = y + (irAxle - 60) * sinf(th);
          follow("Following line");
        }
        else if (s > 500) halt("Stopped: no line at start");
        if (step == 0) { lostD = 0; step = 1; }
        break;

      case M_FOLLOW:
        if (stage == S_BOX && !carrying && seen >= 4 && count && !wide() && fabsf(pos) < 2 * irPitch) {
          enter(M_PICK);
          set(0, 0);
          msg = "Box seen";
          break;
        }
        if (stage == S_FINAL && (!count || wide())) {
          holdTh = lineTh();
          enterFinish();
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
          if (wideD == 0) holdTh = lineTh();
          wideD += ds;
          straight(creepSpd);
          if (wideD > 3) { comeTh = th; trailAtWide = nTrail - 1; startCreep(); }
          break;
        }
        wideD = 0;
        holdTh = th;
        linePos = pos;
        // something ahead may be the box: be slow enough to stop in front of it
        steer(stage == S_FINAL ? rampSpd : stage == S_BOX && !carrying && boxDist < pickTof + 150 ? fminf(baseSpd, creepSpd) : baseSpd);
        snapHeading();
        lineAdd();
        break;

      case M_CREEP: creep(); break;

      case M_ADVANCE: {  // drive the axle onto (jx, jy), forwards or backwards
        if (bothWalls()) endWalls += fabsf(ds);
        if (step == 10) {  // turn to the wanted heading first
          float d = wrapA(holdTh - th);
          if (fabsf(d) > 2 * DEG) { set(0, clampF(4 * d, -1.6f, 1.6f) + (d > 0 ? 0.15f : -0.15f)); break; }
          step = 0;
        }
        float dx = jx - x, dy = jy - y;
        float f = dx * cosf(th) + dy * sinf(th), l = -dx * sinf(th) + dy * cosf(th);
        if (step == 0 && fabsf(f) > 2) {
          float sp = fminf(creepSpd, sqrtf(accel * fabsf(f)) + 15);
          if (f > 30) holdTh = wrapA(th + atan2f(l, f));
          if (goesOn && f > 0 && isClear()) { steer(sp); holdTh = th; }
          else straight(f > 0 ? sp : -sp);
          break;
        }
        if (step == 0) next();
        set(0, 0);
        if (waited(120) && !quick()) {
          if (!looked && ((cleanRead && readJn > 0.5f) || (haveRead && circle < 0.5f))) { judgeClean(); break; }
          enter(M_SCAN); msg = "Looking around"; }
        break;
      }

      case M_SCAN: scan(); break;

      case M_TURN: {
        if (step == 0) {
          float d = wrapA(turnDirTo - th);
          turnDir = d > 0 ? 1 : -1;
          turnGoal = fabsf(d);
          if (uTurnDir && turnGoal > 165 * DEG) {  // the simulator tests both ways round
            if (uTurnDir != turnDir) turnGoal = 2 * PI_F - turnGoal;
            turnDir = uTurnDir;
          }
          step = 1;
        }
        float rem = turnGoal - turnDir * turned;  // goes negative after passing the exit
        bool centred = rem < turnTol && count && !wide() && fabsf(pos) < 0.9f * irPitch;
        bool facing = rem <= 0 && count && (turnTol < 20 * DEG || wide());  // maybe over another junction
        if (centred) {  // the exit's direction is known, so this shows the slip of the turn itself
          float d = wrapA(turnDirTo + atan2f(pos, irAxle) - th);
          if (learnDir) {  // first time: learn the exact direction instead
            float part = (turnTol > 20 * DEG ? 1 : 0.5f) * d;  // half is the exit's real angle, half is our own error
            if (isBend) bendOut = wrapA(bendOut - part);
            else node[curNode].e[curExit].dir = wrapA(turnDirTo - part);
            th = wrapA(th + d - part);
          } else if (fabsf(d) > (turnTol < 14 * DEG ? 5 : 1) * DEG) th = wrapA(th + d);
        }
        if (centred || facing) {
          set(0, 0);
          w = 0;
          if (isBend && !checkExit) { addBend(); isBend = false; }
          learnDir = false;
          if (checkExit) { checkExit = false; enter(M_VERIFY); msg = "Is this exit real?"; break; }
          follow("Following line");
          nearNode();
          break;
        }
        if (rem < -turnTol - 20 * DEG && checkExit && !isBend && circle < 0.5f) {  // no such exit: take another
          set(0, 0);
          w = 0;
          node[curNode].e[curExit].dead = true;
          curExit = cameByExit;
          decide();
          break;
        }
        if (rem < -turnTol - 20 * DEG) { enter(M_RECOVER); recoverDir = -turnDir; msg = "Searching for line"; break; }
        float full = turnSpd / (track / 2);
        set(0, turnDir * (rem < 40 * DEG ? 0.5f * full : full));
        break;
      }

      case M_VERIFY: verify(); break;

      case M_GAP:
        endWalls = step == 0 ? 0 : bothWalls() ? endWalls + ds : endWalls;
        straight(creepSpd);
        lostD = count ? lostD + ds : 0;
        if (step == 0) { lostD = 0; step = 1; }
        if (lostD > 3) { follow("Following line"); break; }
        if (s > gapMm && !count) {  // look around where the line stopped
          comeTh = th;
          looked = backKnown = cleanRead = roughRead = goesOn = false;
          cleanSides = 0;  // the line just stopped: a line end
          haveRead = true;
          creepTh = th;
          trailAtWide = nTrail - 1;
          goToPoint(-20, clampF(linePos, -20, 20));
        }
        break;

      case M_RECOVER:  // the line left on one side: turn that way, then the other
        if (step == 0) { turnDir = recoverDir ? recoverDir : pos > 0 ? -1 : 1; recoverDir = 0; step = 1; }
        if (count && fabsf(pos) < 1.2f * irPitch) { set(0, 0); w = 0; follow("Following line"); break; }
        if (step == 1 && turnDir * turned > 110 * DEG) { turnDir = -turnDir; turned = 0; step = 2; }
        if (step == 2 && turnDir * turned > 230 * DEG) { halt("Stopped: line lost"); break; }
        set(0, turnDir * 0.6f * turnSpd / (track / 2));
        break;

      case M_PICK: pick(); break;
      case M_DROP: drop(); break;
      case M_ENTER: enterMaze(); break;
      case M_MAZE: v = w = 0; return;  // mission.h drives with the wall follower
      case M_FINISH: finish(); break;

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
  int turnDir = 1, recoverDir = 0, uTurnDir = 0;
  float turnGoal = 0;
};
