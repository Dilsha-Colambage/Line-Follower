# Firmware

- `RoboPath/` is the main sketch: line following, junction map, pick and place, maze, ramp and finish, live map page.
- `LineFollowTest/` is the earlier line-following test sketch, kept as a reference.

Both need an ESP32-S3 with **Arduino core 3.x or newer**. For PlatformIO, open the repository folder: `platformio.ini` builds `RoboPath/` with core 4.0 and fetches the libraries.

## RoboPath sketch

Libraries: `ESP32Encoder`, `Adafruit VL53L0X`, `Adafruit SSD1306`. Flash through the `COM` port with **USB CDC On Boot: Disabled** (GPIO 20 drives the lift servo).

| File | Contents |
| --- | --- |
| `brain.h` | Decisions: line following, junctions, map, pick and place. No Arduino code. |
| `wall.h` | Wall following with the ToF sensors |
| `mission.h` | Joins line, box, maze and finish for the full run |
| `params.h` | Every tunable value |
| `RoboPath.ino` | Pins, sensors, motors, servos, tasks, web server |
| `web_page.h` | Tuning page with the live map |

### How it works

1. A PID on the line position sets the turn rate. A second loop holds each wheel's speed using the encoders.
2. When the black is wider than a line, it may be a junction, a corner or just a tight curve. The robot creeps on to find the centre, puts its axle there and turns to the exit it wants (see "Reading a junction" below). A long black patch is a square instead.
3. Two exits = a bend, one = a line end, three or more = a junction. Junctions are stored in a map. It takes an untried exit first (straight, left, right). If there is none, it drives back to the nearest junction that has one. Before using a new exit it backs up 6 cm to check that the line really connects.
4. Box: front ToF sees it, arm down, jaws open, drive up to it, grip, lift, then creep forward to confirm the black square that the box was hiding.
5. Drop: on the next square that is not the start or the pickup square, reverse a little, arm down, open, reverse, stop.

An empty square found before the box is remembered as the drop square.

**Reading a junction.** The robot does not circle. While it creeps over the black it notes which side sensors see black
and whether the line goes on: whole array then nothing = T, one side then nothing = corner, one side then line = side
branch, whole array then line = crossroad, nothing at all = line end. A slanted branch reaches the outer sensor earlier or
later than the one next to it, which gives its rough angle; the exact one is learned when the robot first turns into it.
Places already on the map (within 45 to 75 mm of where they should be) use the saved exits. The old full turn can be
switched on for unclear junctions: "Turn a full circle at unclear junctions".

### First set-up, in this order

Join Wi-Fi `RoboPath-Tuner` (12345678) and open http://192.168.4.1. To stop switching networks, enter your
home Wi-Fi or phone hotspot (2.4 GHz) once under **Wi-Fi** on that page. The robot then joins it at every
start: open http://robopath.local or the address shown on the OLED. `RoboPath-Tuner` always stays on. Lift the wheels for step 1.

1. **Test left / right wheel**: each must roll forward. If not, use "Reverse left/right motor".
2. **Encoder: start**, roll the robot exactly 1 m forward by hand, **Encoder: 1 m done**. This also fixes a reversed encoder. Do not skip it: the map needs it.
3. **Drive 1 m**: measure it. **Turn 5 times**: it must end facing the same way. If it turned too far, lower "Wheel spacing"; if too little, raise it. (Small errors are also corrected during the first junction checks.)
4. **Calibrate** the IR sensors (same method as LineFollowTest; its saved calibration is reused).
5. **Save settings**, put the robot on the start square facing the line, and press Start.

Gripper, once fitted: set the four servo angles first, then switch on "Gripper fitted". All angles start at 90 so nothing moves by surprise. "Box seen" must be longer than the gripper's reach, or it lowers onto the box.

Official runs: hold the button during reset to keep Wi-Fi off. The map still works.

## Full run

**Start** on the web page, or the button on the robot, does every task in order. Switch off **All tasks** to stop after placing the box.

1. Line, box and drop square as above.
2. Back to the junction, then to the maze. The robot already checks every line end for walls on both sides while it looks for the squares, and marks the maze as M on the map. If it has not seen the maze yet, it tries the line ends one by one and creeps on up to 350 mm there.
3. Maze: see the wall following test below. The maze is over when a line is seen again, or when the walls end.
4. Along the line and over the ramp ("Speed after the maze"). On top of the ramp the sensors hang in the air, so the robot goes straight on when it sees all black or nothing. If the line comes back, it was the ramp.
5. Finish: black for 190 mm, or a black square with nothing after it.

## Wall following test

`wall.h` follows walls with the three ToF sensors. The test needs no IR calibration.

1. Put the robot in the middle of a corridor facing a wall, with its **wheels** where it should turn. Read "ToF front" on the web page and enter it as "Turn when front wall is at".
2. Put it between two walls at the start and press **Wall following**. It measures the corridor, stays in the middle, and at a front wall turns 90 degrees to the open side.
3. It stops after 400 mm without any wall, or with STOP or the button on the robot.

## Planned responsibilities

- Read and calibrate sensors.
- Follow the line and recognize junctions or route markers.
- Detect, pick up, carry, and release the box.
- Navigate the maze and ramp, then stop at the finish.
- Handle startup, safe stopping, and sensor or actuator failures.
