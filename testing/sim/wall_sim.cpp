// PC simulator for firmware/RoboPath/wall.h: drives made-up mazes.
//   g++ -O2 -Wall -o /tmp/wall_sim testing/sim/wall_sim.cpp && /tmp/wall_sim
//   /tmp/wall_sim 1 400 3     maze 1, corridors 400 mm wide, seed 3, with a log
//   /tmp/wall_sim -1 0 0 2.5  everything, with 2.5 times the slip and sideways pull
// Sensor places and robot outline are estimates: measure them on the real robot.
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
#include "../../firmware/RoboPath/wall.h"
using namespace std;

struct Seg { float x1, y1, x2, y2; };
const float FRONT = 133, SIDE_X = 60, SIDE_Y = 50, NOSE = 135, TAIL = 50, HALF = 65;

// A maze is a row of moves on a grid: F = one cell on, L / R = turn. Walls go round every cell.
static vector<Seg> build(const string &path, float c) {
  vector<pair<int, int>> cell = {{0, 0}};
  int x = 0, y = 0, dx = 1, dy = 0;
  for (char m : path) {
    if (m == 'L') { int t = dx; dx = -dy; dy = t; }
    else if (m == 'R') { int t = dx; dx = dy; dy = -t; }
    else { x += dx; y += dy; cell.push_back({x, y}); }
  }
  vector<Seg> w;
  auto next = [&](size_t i, int ax, int ay) {  // is that neighbour the cell before or after?
    return (i > 0 && cell[i - 1] == make_pair(ax, ay)) || (i + 1 < cell.size() && cell[i + 1] == make_pair(ax, ay));
  };
  for (size_t i = 0; i < cell.size(); i++) {
    int a = cell[i].first, b = cell[i].second;
    float x0 = (a - 0.5f) * c, x1 = x0 + c, y0 = (b - 0.5f) * c, y1 = y0 + c;
    bool last = i + 1 == cell.size();
    if (!next(i, a + 1, b) && !(last && dx == 1)) w.push_back({x1, y0, x1, y1});
    if (!next(i, a - 1, b) && !(last && dx == -1) && i) w.push_back({x0, y0, x0, y1});
    if (!next(i, a, b + 1) && !(last && dy == 1)) w.push_back({x0, y1, x1, y1});
    if (!next(i, a, b - 1) && !(last && dy == -1)) w.push_back({x0, y0, x1, y0});
  }
  return w;
}
static float ray(const vector<Seg> &ws, float x, float y, float a) {
  float best = 9999, dx = cosf(a), dy = sinf(a);
  for (auto &s : ws) {
    float ex = s.x2 - s.x1, ey = s.y2 - s.y1, d = dx * ey - dy * ex;
    if (fabsf(d) < 1e-6f) continue;
    float t = ((s.x1 - x) * ey - (s.y1 - y) * ex) / d, u = ((s.x1 - x) * dy - (s.y1 - y) * dx) / d;
    if (t > 0 && u >= 0 && u <= 1) best = fminf(best, t);
  }
  return best;
}
static bool cross(const Seg &a, const Seg &b) {
  auto side = [](const Seg &s, float x, float y) { return (s.x2 - s.x1) * (y - s.y1) - (s.y2 - s.y1) * (x - s.x1); };
  return side(a, b.x1, b.y1) * side(a, b.x2, b.y2) < 0 && side(b, a.x1, a.y1) * side(b, a.x2, a.y2) < 0;
}

int main(int argc, char **argv) {
  const char *maze[] = {"FFFFF", "FFLFFRFFRFFLFF", "FFRFRFFLFLFFF", "FLFRFLFRFF", "FFFLFFLFFRFFFRFF"};
  int onlyM = argc > 1 ? atoi(argv[1]) : -1, seed0 = argc > 3 ? atoi(argv[3]) : 0, bad = 0;
  vector<float> widths = {350, 400, 450};
  if (argc > 2 && atof(argv[2]) > 0) widths = {(float)atof(argv[2])};
  float hard = argc > 4 ? atof(argv[4]) : 1;
  for (int m = 0; m < 5; m++) for (float c : widths) {
    if (onlyM >= 0 && m != onlyM) continue;
    auto ws = build(maze[m], c);
    int ok = 0, seeds = seed0 ? 1 : 100, corners = 0;
    for (const char *p = maze[m]; *p; p++) corners += *p != 'F';
    float t = 0, room = 1e9f;
    string why;
    for (int n = 0; n < seeds; n++) {
      mt19937 rng(seed0 ? seed0 : n + 1);
      auto rnd = [&](float s) { return normal_distribution<float>(0, s)(rng); };
      for (auto &p : P) *p.v = p.def;
      wallFront = clampF(c / 2 - FRONT, 20, 400);  // the axle stops in the middle of the next corridor
      WallFollower f;
      WheelPI pl, pr;
      float X = rnd(10), Y = rnd(15), T = rnd(4 * DEG), vl = 0, vr = 0, spin = 1, pull = 0;
      float gL = 1 + rnd(0.05f), gR = 1 + rnd(0.05f), sL = 1 + rnd(0.004f), sR = 1 + rnd(0.004f);
      int tof[3] = {-1, -1, -1};
      bool hit = false;
      const char *last = "";
      f.begin();
      const uint32_t t0 = 5000000;  // the robot has been on for a while
      uint32_t ms = 0;
      for (; ms < 120000 && f.running && !hit; ms += 5) {
        uint8_t fresh = 0;
        for (int i = 0; i < 3; i++) if (ms % 35 == (uint32_t)i * 10) {
          float ox = i == 1 ? FRONT : SIDE_X, oy = i == 1 ? 0 : i == 0 ? SIDE_Y : -SIDE_Y, a = T + (1 - i) * PI_F / 2, d = 9999;
          float px = X + ox * cosf(T) - oy * sinf(T), py = Y + ox * sinf(T) + oy * cosf(T);
          for (int k = -2; k <= 2; k++) d = fminf(d, ray(ws, px, py, a + k * 5 * DEG));  // the sensor sees a cone
          tof[i] = d > 1200 ? -1 : lroundf(fmaxf(d + rnd(4), 0));
          fresh |= 1 << i;
        }
        if (ms % 1000 == 0) { spin = 1 + rnd(0.03f * hard); pull = rnd(2 * hard * DEG / 100); }
        float dl = vl * 0.005f, dr = vr * 0.005f, ds = (dl + dr) / 2;
        T += (dr - dl) / track * spin + pull * ds;
        X += ds * cosf(T);
        Y += ds * sinf(T);
        f.tick(dl * sL, dr * sR, tof, fresh, 0.005f, t0 + ms);
        float ul = pl.update(f.v - f.w * track / 2, dl * sL, 0.005f), ur = pr.update(f.v + f.w * track / 2, dr * sR, 0.005f);
        auto motor = [](float &sp, float u, float g) {
          float goal = fabsf(u) < 25 ? 0 : (fabsf(u) - 25) * 2.9f * g * (u > 0 ? 1 : -1);
          sp += (goal - sp) * 0.005f / 0.06f;
        };
        motor(vl, ul, gL);
        motor(vr, ur, gR);
        float qx[4] = {NOSE, NOSE, -TAIL, -TAIL}, qy[4] = {HALF, -HALF, -HALF, HALF}, wx[4], wy[4];
        for (int k = 0; k < 4; k++) { wx[k] = X + qx[k] * cosf(T) - qy[k] * sinf(T); wy[k] = Y + qx[k] * sinf(T) + qy[k] * cosf(T); }
        for (auto &s : ws) for (int k = 0; k < 4; k++) {
          int j = (k + 1) % 4;
          hit |= cross(s, {wx[k], wy[k], wx[j], wy[j]});
          float ex = s.x2 - s.x1, ey = s.y2 - s.y1, u = clampF(((wx[k] - s.x1) * ex + (wy[k] - s.y1) * ey) / (ex * ex + ey * ey), 0, 1);
          room = fminf(room, hypotf(wx[k] - s.x1 - u * ex, wy[k] - s.y1 - u * ey));
        }
        if (seed0 && f.msg != last) { last = f.msg; printf("  %5.1fs  x%5.0f y%5.0f th%5.0f  L%5d F%5d R%5d  %s\n", ms / 1000.0, X, Y, wrapA(T) / DEG, tof[0], tof[1], tof[2], f.msg); }
      }
      bool good = !hit && !f.running && f.turns == corners && strstr(f.msg, "end of the maze");
      if (good) { ok++; t += ms / 1000.0f; }
      else if (why.empty()) why = "seed " + to_string(seed0 ? seed0 : n + 1) + ": " + (hit ? string("hit a wall") : f.running ? string("time out") : string(f.msg)) + ", turns " + to_string(f.turns) + " of " + to_string(corners);
    }
    bad += ok < seeds;
    printf("maze %d, %3.0f mm corridor  %3d/%d  avg %5.1f s  closest %3.0f mm  %s\n", m, c, ok, seeds, ok ? t / ok : 0, room, why.c_str());
  }
  return bad ? 1 : 0;
}
