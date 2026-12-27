# Firmware

- `RoboPath/` is the main sketch: line following, junction map, pick and place, live map page. The maze and ramp stages are not written yet.
- `LineFollowTest/` is the earlier line-following test sketch, kept as a reference.

Both need an ESP32-S3 with **Arduino core 3.x or newer**. For PlatformIO, open the repository folder: `platformio.ini` builds `RoboPath/` with core 4.0 and fetches the libraries.

## RoboPath sketch

Libraries: `ESP32Encoder`, `Adafruit VL53L0X`, `Adafruit SSD1306`. Flash through the `COM` port with **USB CDC On Boot: Disabled** (GPIO 20 drives the lift servo).

| File | Contents |
| --- | --- |
| `brain.h` | Decisions: line following, junctions, map, pick and place. No Arduino code. |
| `params.h` | Every tunable value |
| `RoboPath.ino` | Pins, sensors, motors, servos, tasks, web server |
| `web_page.h` | Tuning page with the live map |

### How it works

1. A PID on the line position sets the turn rate. A second loop holds each wheel's speed using the encoders.
2. When the black is wider than a line, the robot creeps forward and measures distances. That tells a corner, side branch, T, crossroad and square apart.
3. Junctions are stored in a map. It takes an untried exit first (straight, left, right). If there is none, it drives back to the nearest junction that has one.
4. Box: front ToF sees it, arm down, jaws open, drive up to it, grip, lift, then creep forward to confirm the black square that the box was hiding.
5. Drop: on the next square that is not the start or the pickup square, reverse a little, arm down, open, reverse, stop.

An empty square found before the box is remembered as the drop square.

### First set-up, in this order

Join Wi-Fi `RoboPath-Tuner` (12345678) and open http://192.168.4.1. Lift the wheels for step 1.

1. **Test left / right wheel**: each must roll forward. If not, use "Reverse left/right motor".
2. **Encoder: start**, roll the robot exactly 1 m forward by hand, **Encoder: 1 m done**. This also fixes a reversed encoder. Do not skip it: the map needs it.
3. **Drive 1 m**: measure it. **Turn 5 times**: it must end facing the same way. If it turned too far, lower "Wheel spacing"; if too little, raise it.
4. **Calibrate** the IR sensors (same method as LineFollowTest; its saved calibration is reused).
5. **Save settings**, put the robot on the start square facing the line, and press Start.

Gripper, once fitted: set the four servo angles first, then switch on "Gripper fitted". All angles start at 90 so nothing moves by surprise. "Box seen" must be longer than the gripper's reach, or it lowers onto the box.

Official runs: hold the button during reset to keep Wi-Fi off. The map still works.

## Planned responsibilities

- Read and calibrate sensors.
- Follow the line and recognize junctions or route markers.
- Detect, pick up, carry, and release the box.
- Navigate the maze and ramp, then stop at the finish.
- Handle startup, safe stopping, and sensor or actuator failures.
