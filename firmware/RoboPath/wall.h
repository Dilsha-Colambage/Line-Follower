#pragma once
// Wall following with the three ToF sensors. No Arduino code: testing/sim/wall_sim.cpp runs it on a PC.
//
// 0. Start between two walls: it measures the corridor (wallAuto).
// 1. Two walls: stay in the middle. One wall: keep wallGap from it. No wall: drive straight.
// 2. Wall in front: stop, measure left and right, turn 90 degrees to the open side.
// 3. Both sides closed: turn back. No wall anywhere for wallOut mm: stop, the maze is over.
#include "brain.h"

struct WallFollower {
  float v = 0, w = 0;  // wanted speed mm/s and turn rate rad/s
  bool running = false, wallsEnded = false;
  const char *msg = "Ready";
  int turns = 0;

  void begin() {
    v = w = th = hold = open = offNow = moved = 0;
    walls = 0;
    measured = false;
    gap = wallGap;
    openAt = wallMax;
    turns = near = 0;
    for (int i = 0; i < 3; i++) got[i] = 0;
    running = true;
    wallsEnded = false;
    first = true;  // the clock is only known at the next tick
    enter(LOOK, "Looking for walls");
  }
  bool driving() const { return running && step == DRIVE; }
  void halt(const char *why) { v = w = 0; running = false; msg = why; }

  // dL, dR: wheel travel in mm. tof: left, front, right in mm, -1 = nothing in range.
  // fresh: bit i is set when tof[i] is a new reading.
  void tick(float dL, float dR, const int *tof, uint8_t fresh, float dt, uint32_t ms) {
    now = ms;
    if (first) { since = ms; first = false; }
    if (!running) { v = w = 0; return; }
    float ds = (dL + dR) / 2, wantV = 0, wantW = 0;
    th = wrapA(th + (dR - dL) / track);
    for (int i = 0; i < 3; i++)
      if (fresh >> i & 1) {
        hist[i][got[i]++ % 3] = tof[i] < 0 ? FAR : tof[i];
        dist[i] = got[i] < 3 ? hist[i][(got[i] - 1) % 3] : median(hist[i]);
      }
    float L = dist[0], F = dist[1], R = dist[2];

    switch (step) {
      case LOOK:  // wait until every sensor has given a few readings
        if (got[0] >= 3 && got[1] >= 3 && got[2] >= 3) {
          if (wallAuto > 0.5f && L < 500 && R < 500) {
            gap = (L + R) / 2;
            openAt = gap + fmaxf(gap, 70);
            measured = true;
          }
          enter(DRIVE, "Following walls");
        }
        else if (now - since > 1500) halt("Stopped: a ToF sensor gives no readings");
        break;

      case DRIVE: {
        bool l = L < openAt, r = R < openAt;
        if (l && r && measured && fabsf(L + R - 2 * gap) > 50) {  // one of them sees round a corner
          if (L > R) l = false; else r = false;
        }
        open = l || r || F < 2 * openAt ? 0 : open + ds;
        if (open > wallOut) { wallsEnded = true; halt("No walls left: end of the maze"); break; }
        // off > 0: too far to the right
        float off = l && r ? (L - R) / 2 : l ? L - gap : r ? gap - R : 0;
        off = clampF(off, -80, 80);
        msg = l && r ? "Between two walls" : l ? "Following left wall" : r ? "Following right wall" : "No side wall: straight on";
        // The encoders say how the distance to the walls should change. If it changes differently, the
        // heading is wrong (inexact turn, slip, pull to one side): correct the direction of the walls.
        int now2 = l + 2 * r;
        if (now2 != walls) { walls = now2; offNow = off; moved = 0; }
        offNow -= ds * sinf(wrapA(th - hold));
        moved += ds;
        if (walls && (fresh & (l && r ? 5 : l ? 1 : 4))) {
          float miss = off - offNow;
          if (fabsf(miss) > 25) offNow = off;  // a jump is another piece of wall, not drift
          else {
            offNow += miss * fminf(1, moved / 25);
            hold = wrapA(hold + clampF(miss, -10, 10) * moved / 1600);
          }
          moved = 0;
        }
        float aim = hold + clampF(wallKp * offNow, -wallAng, wallAng) * DEG;
        wantW = clampF(5 * wrapA(aim - th), -1.5f, 1.5f);
        wantV = F < FAR ? clampF(1.5f * (F - wallFront) + 35, 35, wallSpd) : wallSpd;
        if (fresh >> 1 & 1) near = F <= wallFront ? near + 1 : 0;
        if (near >= 2) { sumL = sumR = 0; nL = nR = 0; enter(MEASURE, "Wall in front"); }
        break;
      }

      case MEASURE:
        if (now - since < 150) break;  // standing still first
        if (fresh & 1) { sumL += tof[0] < 0 ? FAR : tof[0]; nL++; }
        if (fresh & 4) { sumR += tof[2] < 0 ? FAR : tof[2]; nR++; }
        if (nL >= 4 && nR >= 4) {
          float l = sumL / nL, r = sumR / nR, a = l > r ? 90 : -90;
          const char *why = l > r ? "Turning left" : "Turning right";
          if (l < openAt && r < openAt) { a = 180; why = "Closed: turning back"; }
          hold = wrapA(hold + a * DEG);  // along the walls, not along the robot
          dir = wrapA(hold - th) > 0 || a == 180 ? 1 : -1;
          turns++;
          enter(TURN, why);
        }
        break;

      case TURN: {
        float rem = wrapA(hold - th);
        if (dir * rem < -90 * DEG) rem += dir * 2 * PI_F;  // turning back may go past 180
        if (fabsf(rem) < 1.5f * DEG) { enter(SETTLE, "Turned"); break; }
        wantW = clampF(4 * rem, -turnSpd / (track / 2), turnSpd / (track / 2)) + (rem > 0 ? 0.2f : -0.2f);
        if (now - since > 6000) halt("Stopped: could not finish the turn");
        break;
      }

      case SETTLE:
        if (now - since < 200) break;
        near = 0;
        open = 0;
        walls = 0;
        offNow = moved = 0;
        enter(DRIVE, "Following walls");
        break;
    }
    if (!running) return;
    float dv = accel * dt, dw = 8 * accel / track * dt;
    v += clampF(wantV - v, -1.5f * dv, dv);
    w += clampF(wantW - w, -dw, dw);
  }

 private:
  static constexpr float FAR = 2000;
  enum Step : uint8_t { LOOK, DRIVE, MEASURE, TURN, SETTLE } step = LOOK;
  float th = 0, hold = 0;             // heading, direction of the walls
  float offNow = 0, moved = 0;        // mm to the right of where we want to be; mm since the last reading
  float gap = 0, openAt = 0;          // wanted wall distance; a side reading above this = open
  bool measured = false;              // gap comes from the corridor itself
  int walls = 0;                      // 1 = left, 2 = right, 3 = both
  float dist[3] = {FAR, FAR, FAR}, hist[3][3], open = 0, sumL = 0, sumR = 0;
  int got[3] = {0}, near = 0, nL = 0, nR = 0, dir = 1;
  uint32_t now = 0, since = 0;
  bool first = true;

  void enter(Step s, const char *m) { step = s; msg = m; since = now; }
  static float median(const float *a) {
    float lo = fminf(a[0], a[1]), hi = fmaxf(a[0], a[1]);
    return fmaxf(lo, fminf(hi, a[2]));
  }
};
