// PC simulator: runs firmware/RoboPath/brain.h in made-up arenas.
//   g++ -O2 -Wall -o /tmp/robopath_sim testing/sim/sim.cpp && /tmp/robopath_sim
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
#include "../../firmware/RoboPath/brain.h"
using namespace std;

struct Seg { float x1, y1, x2, y2; };
struct Pt { float x, y; };
struct Arena {
  string name;
  vector<Seg> lines;
  Pt box, drop;
  float half = 35;  // half size of the squares
  float dropAng = 0;  // drop square lies along its line
  void path(vector<Pt> p) { for (size_t i = 1; i < p.size(); i++) lines.push_back({p[i-1].x, p[i-1].y, p[i].x, p[i].y}); }
};
// The robot starts at (0,0) facing +x.
static bool inSq(Pt c, float h, float x, float y, float a = 0) {
  float dx = x - c.x, dy = y - c.y;
  if (a) { float t = dx * cosf(a) + dy * sinf(a); dy = dy * cosf(a) - dx * sinf(a); dx = t; }
  return fabsf(dx) < h && fabsf(dy) < h;
}
static bool black(const Arena &a, float x, float y) {
  if (inSq({0, 0}, 75, x, y) || inSq(a.box, a.half, x, y) || inSq(a.drop, a.half, x, y, a.dropAng)) return true;
  for (auto &s : a.lines) {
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
  return v;
}

static Brain b;
static float hard = 1;  // multiplies wheel size errors
struct Result { bool ok; string why; float t, err; };

static Result run(const Arena &a, unsigned seed, bool verbose) {
  mt19937 rng(seed);
  auto rnd = [&](float s) { return normal_distribution<float>(0, s)(rng); };
  for (auto &p : P) *p.v = p.def;
  const float TOF = 90, JAW = 185;  // from the axle; box is 70 mm, so it is gripped at ToF 60
  float X = rnd(5), Y = rnd(4), T = rnd(2 * DEG), vl = 0, vr = 0, fracL = 0, fracR = 0;
  float gainL = 1 + rnd(0.05f), gainR = 1 + rnd(0.05f), sizeL = 1 + rnd(0.004f * hard), sizeR = 1 + rnd(0.004f * hard), trk = 115 + rnd(0.8f);
  float ema[7] = {0}, tof = -1;
  bool held = false, wasOpen = false;
  Pt box = a.box;
  WheelPI pl, pr;
  b.thBias = 0;
  b.begin();
  Mode last = M_IDLE; const char *lastMsg = "";
  uint32_t ms = 0;
  for (; ms < 400000; ms += 5) {
    int norm[7];
    for (int i = 0; i < 7; i++) {
      float lat = (3 - i) * 15.0f, sum = 0;
      for (int k = 0; k < 4; k++) {  // the sensor spot is a few mm wide
        float fx = 125 + (k & 1 ? 2 : -2), fy = lat + (k & 2 ? 2 : -2);
        float px = X + fx * cosf(T) - fy * sinf(T), py = Y + fx * sinf(T) + fy * cosf(T);
        bool under = !held && inSq(box, 35, px, py);  // a box on the floor hides the black
        sum += under ? 100 : black(a, px, py) ? 950 : 50;
      }
      ema[i] += 0.5f * (sum / 4 + rnd(25) - ema[i]);
      norm[i] = lroundf(clampF(ema[i], 0, 1000));
    }
    bool fresh = ms % 35 == 0;
    if (fresh) {
      float dx = box.x - X, dy = box.y - Y;
      float f = dx * cosf(T) + dy * sinf(T), l = -dx * sinf(T) + dy * cosf(T);
      tof = held ? 60 : f > 0 && fabsf(l) < 35 + 0.1f * f && f < 1000 ? f - 35 - TOF + rnd(4) : -1;
    }
    // true wheel travel this step, then what the encoders report
    float dl = vl * 0.005f, dr = vr * 0.005f;
    float dsT = (dl + dr) / 2, dT = (dr - dl) / trk;
    X += dsT * cosf(T + dT / 2); Y += dsT * sinf(T + dT / 2); T += dT;
    fracL += dl * sizeL * 10.363f; fracR += dr * sizeR * 10.363f;
    float cl = truncf(fracL), cr = truncf(fracR); fracL -= cl; fracR -= cr;
    float ml = cl / 10.363f, mr = cr / 10.363f;

    b.tick(norm, ml, mr, tof, fresh, 0.005f, ms);
    if (verbose && (b.mode != last || b.msg != lastMsg)) {
      printf("  %6.1fs  %-18s %-28s x%6.0f y%6.0f th%5.0f   map error x%4.0f y%4.0f th%5.1f  node %d of %d\n", ms / 1000.0, MODE_NAME[b.mode], b.msg,
             X, Y, wrapA(T) / DEG, b.x - X, b.y - Y, wrapA(b.th - T) / DEG, b.curNode, b.nNodes);
      last = b.mode; lastMsg = b.msg;
    }
    float ul = pl.update(b.v - b.w * track / 2, ml, 0.005f), ur = pr.update(b.v + b.w * track / 2, mr, 0.005f);
    auto motor = [](float &sp, float u, float g) {
      float goal = fabsf(u) < 25 ? 0 : (fabsf(u) - 25) * 2.9f * g * (u > 0 ? 1 : -1);
      sp += (goal - sp) * 0.005f / 0.06f;
    };
    motor(vl, ul, gainL); motor(vr, ur, gainR);

    Pt jaw = {X + JAW * cosf(T), Y + JAW * sinf(T)};
    if (wasOpen && !b.jawOpen && b.armDown && !held && hypotf(jaw.x - box.x, jaw.y - box.y) < 15) held = true;
    if (b.jawOpen && held) held = false;
    if (held) box = jaw;
    wasOpen = b.jawOpen;
    if (b.mode == M_IDLE) break;
  }
  float err = hypotf(box.x - a.drop.x, box.y - a.drop.y);
  bool ok = b.finished && err < 25;
  return {ok, ms >= 400000 ? "time out" : b.msg, ms / 1000.0f, err};
}

// Usage: sim            all arenas, 100 seeds each
//        sim 3          arena 3 only
//        sim 3 17       arena 3, seed 17, with a step by step log
//        sim 3 0 2      arena 3 with wheel size errors twice as large
int main(int argc, char **argv) {
  int only = argc > 1 ? atoi(argv[1]) : -1, seed = argc > 2 ? atoi(argv[2]) : 0, bad = 0;
  if (argc > 3) hard = atof(argv[3]);
  auto list = arenas();
  for (int n = 0; n < (int)list.size(); n++) {
    if (only >= 0 && n != only) continue;
    int ok = 0, seeds = seed ? 1 : 100;
    float t = 0, worst = 0;
    string why;
    for (int i = 0; i < seeds; i++) {
      Result r = run(list[n], seed ? seed : i + 1, seed != 0);
      if (r.ok) { ok++; t += r.t; worst = fmaxf(worst, r.err); }
      else if (why.empty()) why = "seed " + to_string(i + 1) + ": " + r.why + ", box " + to_string((int)r.err) + " mm off";
    }
    bad += ok < seeds;
    printf("%d %-30s %3d/%d  avg %5.1f s  worst placing %2.0f mm  %s\n", n, list[n].name.c_str(), ok, seeds, ok ? t / ok : 0, worst, why.c_str());
  }
  return bad ? 1 : 0;
}
