# RoboPath Challenge Robot

Planning repository for the RoboPath Challenge, an autonomous embedded-systems robot project. The firmware follows lines, maps junctions, and picks and places the box; the maze and ramp stages are still to be written. See `firmware/README.md`.

## Challenge overview

The robot must autonomously follow a black line to collect a box, return to a junction and place it in the designated area, then navigate a maze and ramp to the finish.

## Competition constraints

- Maximum robot footprint: **25 cm long × 20 cm wide**; no height limit is stated.
- The robot must navigate independently after placement, with no remote assistance or manual movement.
- Power must be carried onboard.
- The robot must operate under varying ambient lighting.
- Arena line width: **3 cm**.
- Box: **70 × 70 mm**, weighing **15–20 g**.
- Ramp: **200 mm** long and **60 mm** high, as shown in the brief.

Treat the competition brief and any later official clarifications as authoritative. Record unresolved details in `docs/README.md` rather than assuming specifications.

## Project structure

- `docs/` — competition requirements, planning notes, and report preparation.
- `mechanical/` — chassis, dimensions, pickup mechanism, and mechanical design.
- `electronics/` — component selection, power, wiring, and circuit documentation.
- `firmware/` — robot code (`RoboPath/` is the main sketch) and set-up steps.
- `testing/` — test plans, results, and calibration records.

Each folder README describes what belongs there and what the team should decide or document. Add implementation files only when the team is ready to begin that work.

## Competition task sequence

1. Start at the designated start square and follow the line to the box.
2. Detect and pick up the box.
3. Return to the junction and deliver the box to the designated area.
4. Enter and navigate the maze, climb the ramp, and reach the finish.

## Marking criteria

| Criterion | Weight |
| --- | ---: |
| Constraint compliance | 10% |
| Task completion | 40% |
| Design | 15% |
| Documentation | 20% |
| Individual viva | 15% |

## Team

Add the team name and 4–5 member names here when confirmed. The brief lists **27 July 2026** as the team-submission deadline.
