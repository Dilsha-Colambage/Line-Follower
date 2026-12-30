#pragma once
// Every tunable value. No Arduino code here: the PC simulator uses this file too.
// Units: mm, mm/s, degrees, ms unless the label says otherwise.

float kp, ki, kd, baseSpd, slow, creepSpd, turnSpd, accel;
float emaA, overN, median, noiseF, lineThr, blackHi, irFlip;
float wKp, wKi, wFf, minPwm, maxPwm, invL, invR;
float tpmL, tpmR, encInvL, encInvR, track, irAxle, irPitch, snap90;
float sqMm, gapMm, mergeMm;
float quickJn, readJn, circle;
float pickTof, grabTof, confMm, needSq, dropBack, dropClear;
float wallSpd, wallKp, wallAuto, wallAng, wallGap, wallMax, wallFront, wallOut;
float allTasks, wallSee, rampSpd, endMm;
float gripOn, gOpen, gClose, aUp, aDown, servoSpd, servoMs;

struct Param {
  const char *key, *group, *label;
  float *v;
  float def, mn, mx, step;  // mn=0, mx=1, step=1 is shown as a switch
};

Param P[] = {
  {"kp",      "Line PID", "Kp (steering strength)",           &kp,      13.5,    0,   30,   0.1},
  {"ki",      "Line PID", "Ki",                               &ki,      0,    0,   20,   0.1},
  {"kd",      "Line PID", "Kd",                               &kd,      0.1,  0,   2,    0.01},
  {"baseSpd", "Line PID", "Line speed (mm/s)",                &baseSpd, 275,  50,  500,  5},
  {"slow",    "Line PID", "Slow down on curves",              &slow,    0.45,  0,   0.9,  0.05},
  {"creepSpd","Line PID", "Creep speed at junctions (mm/s)",  &creepSpd, 80,  30,  200,  5},
  {"turnSpd", "Line PID", "Wheel speed in turns (mm/s)",      &turnSpd, 95,  40,  300,  5},
  {"accel",   "Line PID", "Acceleration (mm/s2)",             &accel,   750, 200, 4000, 50},

  {"emaA",    "Sensor filter", "EMA alpha (lower = smoother)", &emaA,   0.5,  0.05, 1,   0.05},
  {"overN",   "Sensor filter", "Oversampling (reads)",        &overN,   4,    1,   8,    1},
  {"median",  "Sensor filter", "Median-of-3 spike filter",    &median,  1,    0,   1,    1},
  {"noiseF",  "Sensor filter", "Ignore below (0-1000)",       &noiseF,  150,  0,   500,  10},
  {"lineThr", "Sensor filter", "Black threshold (0-1000)",    &lineThr, 450,  100, 900,  10},
  {"blackHi", "Sensor filter", "Black gives higher ADC",      &blackHi, 1,    0,   1,    1},
  {"irFlip",  "Sensor filter", "IR1 is on the right",         &irFlip,  1,    0,   1,    1},

  {"wKp",     "Wheel speed", "Wheel Kp",                      &wKp,     0.25, 0,   2,    0.01},
  {"wKi",     "Wheel speed", "Wheel Ki",                      &wKi,     2.5,  0,   20,   0.1},
  {"wFf",     "Wheel speed", "PWM per mm/s",                  &wFf,     0.33, 0,   2,    0.01},
  {"minPwm",  "Wheel speed", "PWM to start moving",           &minPwm,  30,   0,   120,  1},
  {"maxPwm",  "Wheel speed", "Max PWM",                       &maxPwm,  230,  50,  255,  1},
  {"invL",    "Wheel speed", "Reverse left motor",            &invL,    0,    0,   1,    1},
  {"invR",    "Wheel speed", "Reverse right motor",           &invR,    0,    0,   1,    1},

  {"tpmL",    "Robot size", "Left encoder counts per metre",  &tpmL,    10171, 500, 100000, 1},
  {"tpmR",    "Robot size", "Right encoder counts per metre", &tpmR,    10153, 500, 100000, 1},
  {"encInvL", "Robot size", "Reverse left encoder",           &encInvL, 1,    0,   1,    1},
  {"encInvR", "Robot size", "Reverse right encoder",          &encInvR, 0,    0,   1,    1},
  {"track",   "Robot size", "Wheel spacing (mm)",             &track,   115,  80,  160,  0.1},
  {"irAxle",  "Robot size", "IR to wheel axle (mm)",          &irAxle,  125,  50,  200,  1},
  {"irPitch", "Robot size", "IR sensor spacing (mm)",         &irPitch, 15,   8,   25,   0.1},
  {"snap90",  "Robot size", "Correct heading to 90 deg lines", &snap90, 1,    0,   1,    1},

  {"sqMm",    "Track", "Square = black for this long (mm)",   &sqMm,    50,   35,  120,  1},
  {"gapMm",   "Track", "Longest gap to cross (mm)",           &gapMm,   50,   10,  110,  5},
  {"mergeMm", "Track", "Same junction if within (mm)",        &mergeMm, 50,   20,  200,  5},

  {"quickJn", "Track", "No look-around at known junctions", &quickJn, 1, 0, 1, 1},
  {"readJn", "Track", "Read right-angle junctions while creeping", &readJn, 1, 0, 1, 1},
  {"circle", "Track", "Turn a full circle at unclear junctions", &circle, 0, 0, 1, 1},
  {"pickTof", "Pick and place", "Box seen: front ToF below (mm)", &pickTof, 60, 40, 500, 5},
  {"grabTof", "Pick and place", "ToF when box is in the jaws (mm)", &grabTof, 17, 0, 300, 1},
  {"confMm",  "Pick and place", "Look for square within (mm)", &confMm, 130,  60,  250,  5},
  {"needSq",  "Pick and place", "Stop if no square under box", &needSq, 1,    0,   1,    1},
  {"dropBack","Pick and place", "Reverse before lowering (mm)", &dropBack, 75, -50, 200, 1},
  {"dropClear","Pick and place", "Reverse after release (mm)", &dropClear, 90, 20,  200, 5},

  {"wallSpd", "Wall following", "Speed (mm/s)",               &wallSpd, 120,  40,  300,  5},
  {"wallKp",  "Wall following", "Kp (degrees per mm off)",    &wallKp,  0.3,  0,   2,    0.05},
  {"wallAng", "Wall following", "Steepest correction (deg)",  &wallAng, 15,   3,   40,   1},
  {"wallAuto","Wall following", "Measure the corridor at the start", &wallAuto, 1, 0, 1, 1},
  {"wallGap", "Wall following", "Wall distance if not measured (mm)", &wallGap, 80, 20, 300, 5},
  {"wallMax", "Wall following", "Side open above, if not measured (mm)",    &wallMax, 200,  60,  800,  10},
  {"wallFront","Wall following", "Turn when front wall is at (mm)", &wallFront, 60, 20, 400, 5},
  {"wallOut", "Wall following", "Stop after no walls for (mm)", &wallOut, 400, 100, 2000, 50},

  {"allTasks","Full run", "All tasks (off = stop after the box)", &allTasks, 1, 0, 1, 1},
  {"wallSee", "Full run", "Maze = walls on both sides within (mm)", &wallSee, 400, 100, 1000, 10},
  {"rampSpd", "Full run", "Speed after the maze, ramp (mm/s)", &rampSpd, 150, 60, 400, 5},
  {"endMm",   "Full run", "Finish = black for this long (mm)", &endMm, 190, 130, 400, 5},

  {"gripOn",  "Gripper", "Gripper fitted (drive servos)",     &gripOn,  0,    0,   1,    1},
  {"gOpen",   "Gripper", "Grip servo: open (deg)",            &gOpen,   90,   0,   180,  1},
  {"gClose",  "Gripper", "Grip servo: closed (deg)",          &gClose,  90,   0,   180,  1},
  {"aUp",     "Gripper", "Lift servo: vertical (deg)",        &aUp,     90,   0,   180,  1},
  {"aDown",   "Gripper", "Lift servo: horizontal (deg)",      &aDown,   90,   0,   180,  1},
  {"servoSpd","Gripper", "Servo speed (deg/s)",               &servoSpd, 180, 20,  600,  10},
  {"servoMs", "Gripper", "Wait for each servo move (ms)",     &servoMs, 900,  100, 4000, 50},
};
const int NP = sizeof(P) / sizeof(P[0]);
