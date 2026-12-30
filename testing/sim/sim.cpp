// PC simulator: runs firmware/RoboPath/brain.h in made-up arenas.
//   g++ -O2 -Wall -o /tmp/robopath_sim testing/sim/sim.cpp && /tmp/robopath_sim
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
#include "../../firmware/RoboPath/mission.h"
using namespace std;

struct Seg { float x1, y1, x2, y2; };
struct Pt { float x, y; };
struct Arena {
  string name;
  vector<Seg> lines;
  Pt box, drop;
  float half = 35;  // half size of the squares
  Pt start = {0, 0};  // centre of the start square; the robot starts on it
  float startHalf = 75;
  bool noBox = false;  // explore only: passes if the map ends up with the right points
  vector<Seg> walls;
  vector<Pt> more;      // further squares the box may go to
  Pt finish = {99999, 0};  // finish square, if it is not the start square
  bool full = false;    // whole task: box, maze, ramp, finish on the start square
  float crest[2] = {0, 0};  // y of the two ramp tops, driven towards +y
  float dropAng = 0;  // drop square lies along its line
  void path(vector<Pt> p) { for (size_t i = 1; i < p.size(); i++) lines.push_back({p[i-1].x, p[i-1].y, p[i].x, p[i].y}); }
};
// The robot starts on the start square facing +x.
static bool inSq(Pt c, float h, float x, float y, float a = 0) {
  float dx = x - c.x, dy = y - c.y;
  if (a) { float t = dx * cosf(a) + dy * sinf(a); dy = dy * cosf(a) - dx * sinf(a); dx = t; }
  return fabsf(dx) < h && fabsf(dy) < h;
}
static bool black(const Arena &a, float x, float y) {
  if (inSq(a.start, a.startHalf, x, y) || inSq(a.box, a.half, x, y) || inSq(a.drop, a.half, x, y, a.dropAng)) return true;
  if (a.full && inSq(a.finish, a.startHalf, x, y)) return true;
  for (auto &q : a.more) if (inSq(q, a.half, x, y)) return true;
  for (auto &s : a.lines) {
    if (x < fminf(s.x1, s.x2) - 15 || x > fmaxf(s.x1, s.x2) + 15 || y < fminf(s.y1, s.y2) - 15 || y > fmaxf(s.y1, s.y2) + 15) continue;
    float dx = s.x2 - s.x1, dy = s.y2 - s.y1, l = dx * dx + dy * dy;
    float t = l > 0 ? clampF(((x - s.x1) * dx + (y - s.y1) * dy) / l, 0, 1) : 0;
    if (hypotf(x - s.x1 - t * dx, y - s.y1 - t * dy) < 15) return true;
  }
  return false;
}

static Arena official(float m) {  // PDF figure; m = -1 mirrors it
  Arena a; a.name = m > 0 ? "official" : "mirrored";
  vector<Pt> p = {{0, 0}, {600, 0}};
  for (int i = 1; i <= 24; i++) p.push_back({600 + 200 * sinf(i * PI_F / 24), -m * (200 - 200 * cosf(i * PI_F / 24))});
  p.push_back({250, -m * 400}); p.push_back({250, -m * 1700}); p.push_back({600, -m * 1700}); p.push_back({600, -m * 2600});
  a.path(p);
  a.path({{600, -m * 2150}, {-50, -m * 2150}});
  a.path({{-50, -m * 1900}, {-50, -m * 2650}});
  a.box = {600, -m * 2635}; a.drop = {-50, -m * 2685};
  return a;
}
// The team's own test track, measured from the photo of 27 Dec 2026 (1.15 mm per pixel).
static Arena homeTrack() {
  Arena a; a.name = "home track";
  auto at = [](float px, float py) { return Pt{(1520 - py) * 1.15f, (450 - px) * 1.15f}; };
  auto arc = [&](float cx, float cy, float r, float from, float to) {
    vector<Pt> p;
    for (int i = 0; i <= 30; i++) { float t = (from + (to - from) * i / 30) * DEG; p.push_back(at(cx + r * cosf(t), cy - r * sinf(t))); }
    a.path(p);
  };
  a.path({at(450, 1520), at(450, 923)});
  arc(450, 815, 108, 0, 360);                                     // roundabout
  a.path({at(450, 707), at(450, 382)});
  arc(547, 382, 97, 180, 0);                                      // U-bend
  a.path({at(644, 382), at(644, 755)});
  arc(739, 755, 95, 180, 270);
  a.path({at(739, 850), at(895, 850), at(1180, 1090), at(1125, 510), at(1440, 510)});  // sharp corner
  a.path({at(1272, 510), at(1340, 1460)});
  a.path({at(1182, 1272), at(1530, 1272)});
  a.start = at(450, 1637); a.startHalf = 135;
  a.box = at(1478, 510); a.drop = at(1568, 1272); a.half = 50;
  return a;
}
// The figure in the guidelines, z mm per pixel. The figure has no dimensions, so z is a guess.
static Arena figure(float z) {
  Arena a; a.name = "whole task, figure x" + to_string(z).substr(0, 3); a.full = true;
  auto at = [&](float px, float py) { return Pt{(309 - py) * z, (52 - px) * z}; };
  vector<Pt> p = {at(52, 309), at(52, 90)};
  for (int i = 1; i <= 24; i++) p.push_back(at(113 - 61 * cosf(i * PI_F / 24), 90 - 61 * sinf(i * PI_F / 24)));
  for (Pt q : {at(174, 200), at(608, 200), at(608, 92), at(907, 92)}) p.push_back(q);
  a.path(p);
  a.path({at(749, 92), at(749, 309)});
  a.path({at(677, 309), at(922, 309)});
  a.path({at(841, 227), at(841, 390)});
  a.path({at(307, 309), at(52, 309)});
  a.box = at(907, 92); a.drop = at(922, 309); a.more = {at(841, 227), at(841, 390)};
  auto wall = [&](vector<Pt> w) { for (size_t i = 1; i < w.size(); i++) a.walls.push_back({w[i-1].x, w[i-1].y, w[i].x, w[i].y}); };
  wall({at(688, 271), at(507, 271), at(507, 338), at(472, 338), at(472, 271), at(291, 271)});
  wall({at(688, 349), at(586, 349), at(586, 415), at(395, 415), at(395, 349), at(291, 349)});
  a.crest[0] = at(248, 309).y; a.crest[1] = at(135, 309).y;
  a.startHalf = 82; a.half = 50;
  return a;
}
// Like the team's track of 30 Dec 2026: the robot passes the maze entrance before it finds the drop square.
static Arena mazeFirst(float w) {  // w = corridor width
  Arena a; a.name = "maze seen before the drop, " + to_string((int)w) + " mm"; a.full = true;
  a.path({{0, 0}, {600, 0}});
  a.path({{350, 0}, {350, 1000}});
  a.path({{180, 800}, {650, 800}});
  a.box = {600, 0}; a.drop = {650, 800};
  float c = 350, h = w / 2, y = 1030;
  auto wall = [&](vector<Pt> p) { for (size_t i = 1; i < p.size(); i++) a.walls.push_back({p[i-1].x, p[i-1].y, p[i].x, p[i].y}); };
  wall({{c + h, y}, {c + h, y + 2.2f * w}, {c - h * 0.7f, y + 2.2f * w}, {c - h * 0.7f, y + 2.6f * w}, {c + h, y + 2.6f * w}, {c + h, y + 4.8f * w}});
  wall({{c - h, y}, {c - h, y + 1.2f * w}, {c - h * 0.7f - w, y + 1.2f * w}, {c - h * 0.7f - w, y + 3.6f * w}, {c - h, y + 3.6f * w}, {c - h, y + 4.8f * w}});
  float l = y + 4.6f * w;
  a.path({{c, l}, {c, l + 1100}});
  a.finish = {c, l + 1100}; a.startHalf = 82; a.half = 50;
  a.crest[0] = l + 350; a.crest[1] = l + 700;
  return a;
}
static float ray(const vector<Seg> &ws, float x, float y, float ang) {
  float best = 9999, dx = cosf(ang), dy = sinf(ang);
  for (auto &s : ws) {
    float ex = s.x2 - s.x1, ey = s.y2 - s.y1, d = dx * ey - dy * ex;
    if (fabsf(d) < 1e-6f) continue;
    float t = ((s.x1 - x) * ey - (s.y1 - y) * ex) / d, u = ((s.x1 - x) * dy - (s.y1 - y) * dx) / d;
    if (t > 0 && u >= 0 && u <= 1) best = fminf(best, t);
  }
  return best;
}

static vector<Arena> arenas() {
  vector<Arena> v = {official(1), official(-1)};
  Arena big = official(1); big.name = "10 cm squares"; big.half = 50; v.push_back(big);
  { Arena a; a.name = "crossroad, dead ends"; a.path({{0,0},{1400,0}}); a.path({{700,-500},{700,900}});
    a.box = {700, 935}; a.drop = {700, -535}; v.push_back(a); }
  { Arena a; a.name = "drop square found first"; a.path({{0,0},{1000,0}}); a.path({{500,0},{500,700},{900,700}});
    a.drop = {1035, 0}; a.box = {935, 700}; v.push_back(a); }
  { Arena a; a.name = "loop"; a.path({{0,0},{1200,0},{1200,700},{500,700},{500,0}}); a.path({{850,700},{850,1200}});
    a.path({{850,0},{850,-500}}); a.box = {850, 1235}; a.drop = {850, -535}; v.push_back(a); }
  { Arena a; a.name = "gap and 45 deg corners"; a.path({{0,0},{400,0}}); a.path({{450,0},{800,0},{1100,300},{1100,900}});
    a.path({{1100,600},{600,600}}); a.box = {1100, 935}; a.drop = {565, 600}; v.push_back(a); }
  { Arena a; a.name = "sharp corner, slanted branch"; a.path({{0,0},{900,0},{500,400},{500,1100}});
    a.path({{500,750},{900,1000}}); a.box = {500, 1135}; a.drop = {930, 1019}; a.dropAng = atan2f(250, 400); v.push_back(a); }
  v.push_back(homeTrack());
  { Arena a = homeTrack(); a.name = "home track, no box"; a.noBox = true; v.push_back(a); }
  // The drop square at different distances (mm) from the crossroad, as in the video of 27 Dec 2026.
  for (int gap : {140, 155, 170, 185, 200, 220}) {
    Arena a; a.name = "square " + to_string(gap) + " mm from cross";
    a.path({{0,0},{700,0}}); a.path({{500,-400},{500,400}});
    a.half = 50; a.drop = {500.0f + gap + 50, 0}; a.box = {500, 435};
    a.path({{700,0},{a.drop.x,0}});
    v.push_back(a);
  }
  v.push_back(figure(4.6f)); v.push_back(figure(5.2f)); v.push_back(mazeFirst(360)); v.push_back(mazeFirst(420));
  return v;
}

static Brain b;
static WallFollower follower;
static Mission mission{b, follower};
static float shift = 0;  // map error in mm put in sideways when leaving a square
static float slipPc = 3;  // wheel slip while turning on the spot, percent, new for every turn
static float pullDeg = 3;  // sideways pull while creeping, degrees per 100 mm; the encoders do not see it
static float hard = 1;  // multiplies wheel size errors
static double offSum = 0; static long offN = 0;  // how far the axle is off the line when it reaches a junction
struct Result { bool ok; string why; float t, err, twist; };
static float offLine(const Arena &a, float x, float y) {
  float best = 1e9f;
  for (auto &s : a.lines) {
    float dx = s.x2 - s.x1, dy = s.y2 - s.y1, l = dx * dx + dy * dy, t = l > 0 ? clampF(((x - s.x1) * dx + (y - s.y1) * dy) / l, 0, 1) : 0;
    best = fminf(best, hypotf(x - s.x1 - t * dx, y - s.y1 - t * dy));
  }
  return best;
}

static Result run(const Arena &a, unsigned seed, bool verbose) {
  mt19937 rng(seed);
  auto rnd = [&](float s) { return normal_distribution<float>(0, s)(rng); };
  for (auto &p : P) *p.v = p.def;
  const float JAW = 185, TOF = JAW - 35 - grabTof;  // from the axle; the box is 70 mm
  float X = a.start.x + rnd(5), Y = a.start.y + rnd(4), T = rnd(2 * DEG), vl = 0, vr = 0, fracL = 0, fracR = 0;
  float gainL = 1 + rnd(0.05f), gainR = 1 + rnd(0.05f), sizeL = 1 + rnd(0.004f * hard), sizeR = 1 + rnd(0.004f * hard), trk = 115 + rnd(0.8f);
  // the casters push the robot a little while it turns; the encoders cannot see that (mm per radian)
  float slipF = rnd(1.5f * hard), slipL = rnd(1.5f * hard);
  float ema[7] = {0}, tof = -1;
  bool held = false, wasOpen = false;
  Pt box = a.noBox ? Pt{99999, 0} : a.box;
  WheelPI pl, pr;
  b.thBias = 0;
  b.trackFix = 1;
  b.uTurnDir = seed % 2 ? 1 : -1;  // turn back to the left or to the right
  b.begin();
  b.full = a.full;
  bool delivered = false, touched = false;
  int side[2] = {-1, -1};
  if (a.full) wallFront = clampF((fabsf(a.walls[0].x1 - a.walls[5].x1)) / 2 - 133, 20, 400);
  Mode last = M_IDLE, prevMode = M_IDLE, spinMode = M_IDLE, pullMode = M_IDLE; int lastN = 1;
  bool wrongLine = false;
  float spin = 1, twist = 0, pull = 0; const char *lastMsg = "";
  uint32_t ms = 0;
  const uint32_t limit = a.noBox ? 500000 : 300000;
  for (; ms < limit; ms += 5) {
    int norm[7];
    for (int i = 0; i < 7; i++) {
      float lat = (3 - i) * 15.0f, sum = 0;
      for (int k = 0; k < 4; k++) {  // the sensor spot is a few mm wide
        float fx = 125 + (k & 1 ? 2 : -2), fy = lat + (k & 2 ? 2 : -2);
        float px = X + fx * cosf(T) - fy * sinf(T), py = Y + fx * sinf(T) + fy * cosf(T);
        bool under = !held && inSq(box, 35, px, py);  // a box on the floor hides the black
        bool air = a.full && b.stage == S_FINAL && ((Y < a.crest[0] && py > a.crest[0] + 15) || (Y > a.crest[0] && Y < a.crest[1] && py > a.crest[1] + 15));
        sum += air ? 950 : under ? 100 : black(a, px, py) ? 950 : 50;
      }
      ema[i] += 0.5f * (sum / 4 + rnd(25) - ema[i]);
      norm[i] = lroundf(clampF(ema[i], 0, 1000));
    }
    bool fresh = ms % 35 == 0;
    if (fresh) {
      float dx = box.x - X, dy = box.y - Y;
      float f = dx * cosf(T) + dy * sinf(T), l = -dx * sinf(T) + dy * cosf(T);
      tof = held ? grabTof : f > 0 && fabsf(l) < 35 + 0.1f * f && f < 1000 ? f - 35 - TOF + rnd(4) : -1;
      for (int k = 0; k < 3 && a.full; k++) {
        float ox = k == 1 ? 133 : 60, oy = k == 1 ? 0 : k == 0 ? 50 : -50, d = 9999;
        for (int m = -2; m <= 2; m++) d = fminf(d, ray(a.walls, X + ox * cosf(T) - oy * sinf(T), Y + ox * sinf(T) + oy * cosf(T), T + (1 - k) * PI_F / 2 + m * 5 * DEG));
        float r = d > 1200 ? -1 : fmaxf(d + rnd(4), 0);
        if (k == 1) { if (r >= 0 && (tof < 0 || r < tof)) tof = r; } else side[k / 2] = lroundf(r);
      }
    }
    // true wheel travel this step, then what the encoders report
    float dl = vl * 0.005f, dr = vr * 0.005f;
    if (b.mode != spinMode) { spinMode = b.mode; spin = b.mode == M_SCAN || b.mode == M_TURN ? 1 + rnd(slipPc / 100) : 1; }
    if (b.mode != pullMode) { if (b.mode == M_CREEP) pull = rnd(pullDeg * DEG / 100); pullMode = b.mode; }
    float dsT = (dl + dr) / 2, dT = (dr - dl) / trk * spin;
    if (b.mode == M_CREEP || b.mode == M_ADVANCE) dT += pull * dsT;
    if (b.mode == M_FOLLOW) twist = fmaxf(twist, fabsf(wrapA(b.th - T)));
    X += dsT * cosf(T + dT / 2); Y += dsT * sinf(T + dT / 2); T += dT;
    float sf = slipF * fabsf(dT), sl = slipL * fabsf(dT);
    X += sf * cosf(T) - sl * sinf(T); Y += sf * sinf(T) + sl * cosf(T);
    fracL += dl * sizeL * 10.363f; fracR += dr * sizeR * 10.363f;
    float cl = truncf(fracL), cr = truncf(fracR); fracL -= cl; fracR -= cr;
    float ml = cl / 10.363f, mr = cr / 10.363f;

    int three[3] = {side[0], (int)lroundf(tof), side[1]};
    mission.tick(norm, ml, mr, three, fresh ? 7 : 0, 0.005f, ms);
    if (verbose && (b.mode != last || b.msg != lastMsg)) {
      printf("  %6.1fs  %-18s %-28s x%6.0f y%6.0f th%5.0f   map error x%4.0f y%4.0f th%5.1f  node %d of %d\n", ms / 1000.0, MODE_NAME[b.mode], b.msg,
             X, Y, wrapA(T) / DEG, b.x - X, b.y - Y, wrapA(b.th - T) / DEG, b.curNode, b.nNodes);
      last = b.mode; lastMsg = b.msg;
    }
    // leaving a square, the robot must head back along its line, not up a neighbouring one
    if (b.mode == M_FOLLOW && prevMode == M_TURN && b.curNode > 0 && Brain::isSquare(b.node[b.curNode].type) && !b.atBend &&
        fabsf(wrapA(b.th - b.node[b.curNode].e[b.curExit].dir)) > 25 * DEG) wrongLine = true;
    if (b.mode == M_TURN && prevMode != M_TURN && b.curNode > 0 && Brain::isSquare(b.node[b.curNode].type)) {
      float e = seed % 4 < 2 ? shift : -shift;
      b.x -= e * sinf(b.th);
      b.y += e * cosf(b.th);
    }
    if (prevMode == M_ADVANCE && b.mode != M_ADVANCE) { offSum += offLine(a, X, Y); offN++; }
    prevMode = b.mode;
    if (verbose && b.lastWidth) { printf("           exit width %.0f at %.0f deg\n", b.lastWidth, wrapA(T) / DEG); b.lastWidth = 0; }
    if (verbose && b.nNodes != lastN) { lastN = b.nNodes; printf("  %6.1fs  NEW POINT %d (%.0f,%.0f), robot x%.0f y%.0f th%.0f, map error x%.0f y%.0f th%.1f, driven %.0f\n", ms / 1000.0, lastN - 1, b.node[lastN-1].x, b.node[lastN-1].y, X, Y, wrapA(T) / DEG, b.x - X, b.y - Y, wrapA(b.th - T) / DEG, b.sinceFix); }
    float ul = pl.update(mission.v() - mission.w() * track / 2, ml, 0.005f), ur = pr.update(mission.v() + mission.w() * track / 2, mr, 0.005f);
    auto motor = [](float &sp, float u, float g) {
      float goal = fabsf(u) < 25 ? 0 : (fabsf(u) - 25) * 2.9f * g * (u > 0 ? 1 : -1);
      sp += (goal - sp) * 0.005f / 0.06f;
    };
    motor(vl, ul, gainL); motor(vr, ur, gainR);

    Pt jaw = {X + JAW * cosf(T), Y + JAW * sinf(T)};
    if (wasOpen && !b.jawOpen && b.armDown && !held && hypotf(jaw.x - box.x, jaw.y - box.y) < 15) held = true;
    if (b.jawOpen && held) { held = false; delivered = true; }
    if (held) box = jaw;
    wasOpen = b.jawOpen;
    if (a.full) {
      float qx[4] = {135, 135, -50, -50}, qy[4] = {65, -65, -65, 65}, wx[4], wy[4];
      for (int k = 0; k < 4; k++) { wx[k] = X + qx[k] * cosf(T) - qy[k] * sinf(T); wy[k] = Y + qx[k] * sinf(T) + qy[k] * cosf(T); }
      auto sd = [](float x1, float y1, float x2, float y2, float x, float y) { return (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1); };
      for (auto &s : a.walls) for (int k = 0; k < 4; k++) {
        int j = (k + 1) % 4;
        touched |= sd(s.x1, s.y1, s.x2, s.y2, wx[k], wy[k]) * sd(s.x1, s.y1, s.x2, s.y2, wx[j], wy[j]) < 0 &&
                   sd(wx[k], wy[k], wx[j], wy[j], s.x1, s.y1) * sd(wx[k], wy[k], wx[j], wy[j], s.x2, s.y2) < 0;
      }
      if (touched) break;
    }
    if (b.mode == M_IDLE) break;
  }
  if (verbose)
    for (int i = 0; i < b.nNodes; i++) {
      if (b.node[i].maze) printf("  MAZE entrance:\n");
      printf("  point %d type %d at %5.0f,%5.0f exits:", i, b.node[i].type, b.node[i].x, b.node[i].y);
      for (int j = 0; j < b.node[i].n; j++) printf("  %.0f->%d", b.node[i].e[j].dir / DEG, b.node[i].e[j].to);
      printf("\n");
    }
  if (a.noBox) {  // everything found exactly once, nothing left untried, no endless new points
    int kinds[5] = {0}, open = 0;
    for (int i = 0; i < b.nNodes; i++) { kinds[b.node[i].type]++; open += b.untried(i) >= 0; }
    bool good = b.mode != M_IDLE && !open && kinds[N_START] == 1 && kinds[N_END] == 2 && kinds[N_SQUARE] == 2 &&
                kinds[N_JUNCTION] >= 4 && kinds[N_JUNCTION] <= 9;
    return {good, to_string(kinds[1]) + " junctions, " + to_string(kinds[2]) + " ends, " + to_string(kinds[3]) + " squares, " +
                  to_string(open) + " open, " + b.msg, ms / 1000.0f, 0, twist / DEG};
  }
  float err = hypotf(box.x - a.drop.x, box.y - a.drop.y);
  for (auto &q : a.more) err = fminf(err, hypotf(box.x - q.x, box.y - q.y));
  if (a.full) {
    bool home = inSq(a.finish.x < 9999 ? a.finish : a.start, a.startHalf, X, Y);
    string bad = touched ? "HIT A WALL" : !delivered || err > 25 ? "box not delivered" : !home ? "not on the finish" : "";
    return {b.finished && bad.empty(), bad + " / " + b.msg, ms / 1000.0f, err, twist / DEG};
  }
  bool lost = wrongLine;
  bool ok = b.finished && err < 25 && !lost;
  return {ok, lost ? "TOOK THE WRONG LINE" : ms >= limit ? "time out" : b.msg, ms / 1000.0f, err, twist / DEG};
}

// Usage: sim            all arenas, 100 seeds each
//        sim 3          arena 3 only
//        sim 3 17       arena 3, seed 17, with a step by step log
//        sim 3 0 2      arena 3 with wheel size errors twice as large
//        sim 3 0 1 20   arena 3 with 20 seeds only
//        sim 3 0 1 20 15  the same, with a 15 mm map error put in at every square
//        sim 3 0 1 20 0 6  the same, with 6 % wheel slip in turns (default 3)
//        sim 3 0 1 20 0 3 6  the same, pulling 6 degrees sideways per 100 mm of creeping (default 3)
int main(int argc, char **argv) {
  int only = argc > 1 ? atoi(argv[1]) : -1, seed = argc > 2 ? atoi(argv[2]) : 0, bad = 0;
  if (argc > 3) hard = atof(argv[3]);
  if (argc > 5) shift = atof(argv[5]);
  if (argc > 6) slipPc = atof(argv[6]);
  if (argc > 7) pullDeg = atof(argv[7]);
  auto list = arenas();
  for (int n = 0; n < (int)list.size(); n++) {
    if (only >= 0 && n != only) continue;
    int ok = 0, seeds = seed ? 1 : argc > 4 ? atoi(argv[4]) : 100;
    float t = 0, worst = 0, twist = 0;
    offSum = offN = 0;
    string why;
    for (int i = 0; i < seeds; i++) {
      Result r = run(list[n], seed ? seed : i + 1, seed != 0);
      twist = fmaxf(twist, r.twist);
      if (r.ok) { ok++; t += r.t; worst = fmaxf(worst, r.err); }
      else if (why.empty()) why = "seed " + to_string(i + 1) + ": " + r.why + ", box " + to_string((int)r.err) + " mm off";
    }
    bad += ok < seeds;
    printf("%d %-30s %3d/%d  avg %5.1f s  worst placing %2.0f mm  map twist %2.0f deg  off line %4.1f mm  %s\n", n, list[n].name.c_str(), ok, seeds, ok ? t / ok : 0, worst, twist, offN ? offSum / offN : 0, why.c_str());
  }
  return bad ? 1 : 0;
}
