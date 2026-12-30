#pragma once
// Joins the parts of a run: the brain (line, box, finish) and the wall follower (maze).
// Used by RoboPath.ino and by testing/sim, so both run exactly the same thing.
#include "brain.h"
#include "wall.h"

struct Mission {
  Brain &b;
  WallFollower &f;
  float whiteD = 0, lineD = 0;
  bool inMaze = false;

  float v() const { return inMaze ? f.v : b.v; }
  float w() const { return inMaze ? f.w : b.w; }

  // tof: left, front, right in mm (-1 = nothing in range); fresh: bit i = new reading.
  void tick(const int *norm, float dL, float dR, const int *tof, uint8_t fresh, float dt, uint32_t ms) {
    b.sideL = tof[0];
    b.sideR = tof[2];
    b.tick(norm, dL, dR, tof[1], fresh >> 1 & 1, dt, ms);
    if (b.mode != M_MAZE) { inMaze = false; return; }
    if (!inMaze) { inMaze = true; whiteD = lineD = 0; f.begin(); }
    f.tick(dL, dR, tof, fresh, dt, ms);
    b.msg = f.msg;
    // The line that starts again at the exit ends the maze. The one we came in on does not count.
    float ds = fabsf(dL + dR) / 2;
    if (!b.count) whiteD += ds;
    lineD = f.driving() && whiteD > 100 && b.isClear() ? lineD + ds : 0;
    if (lineD > 8) { b.afterMaze(true); f.halt("Line found"); }
    else if (!f.running) {
      if (f.wallsEnded) b.afterMaze(false);
      else b.halt(f.msg);
    }
  }
};
