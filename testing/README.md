# Testing and Calibration

Keep test plans, calibration notes, measured results, and trial-run records here. `sim/` holds a PC simulator for the robot's decision code.

## Suggested test stages

- Verify footprint, onboard power, and autonomous startup constraints.
- Calibrate line sensors on the competition surface and under different lighting.
- Test line following, junction decisions, and recovery after losing the line.
- Test box detection, pickup, transport, and placement with a 70 × 70 mm, 15–20 g box.
- Test maze navigation and ramp traversal independently, then run the complete route.
- Record each trial's configuration, conditions, outcome, and changes made.

Use the actual arena or an equivalent trial field where possible. Confirm all acceptance details with the organizers; the brief permits trial runs for calibration.

## Simulator

`sim/sim.cpp` runs the real `firmware/RoboPath/brain.h` in 20 arenas, including the team's own test track (8 and 9) and squares close to a junction (10 to 15) and the whole task in the figure from the guidelines (16 and 17, sizes guessed) and a track where the maze is passed first (18 and 19), with sensor noise, unequal motors and wheel size errors. Run it after every change to `brain.h`:

```
g++ -O2 -o /tmp/robopath_sim testing/sim/sim.cpp && /tmp/robopath_sim
```

`/tmp/robopath_sim 5 7` prints a step by step log of arena 5 with random seed 7. The simulator checks decisions, not real motors, light or the gripper, so its PID values are only a starting point.

`sim/wall_sim.cpp` does the same for wall following (`wall.h`) in five mazes with corridors of 350 to 450 mm. The sensor positions and the robot outline in it are estimates.
