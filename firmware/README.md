# Firmware

`LineFollowTest/` is the line-following test sketch (ESP32-S3, Arduino core 3.x, needs the Adafruit SSD1306 library). The gripper, maze and ramp stages are not written yet.

- Tune it over Wi-Fi: join `RoboPath-Tuner` and open http://192.168.4.1. Hold the button during reset to keep Wi-Fi off.
- Sharp corners: the sketch remembers which side the second line appeared on and turns that way.
- T-junctions: it goes straight on, except after turning back at a line end, when it takes the next side branch. Switch this off with "After turning back, take side branch" in the tuner.

## Planned responsibilities

- Read and calibrate sensors.
- Follow the line and recognize junctions or route markers.
- Detect, pick up, carry, and release the box.
- Navigate the maze and ramp, then stop at the finish.
- Handle startup, safe stopping, and sensor or actuator failures.

## Before implementation

Document the selected hardware and development environment, define interfaces between behavior and hardware drivers, and agree on how to build and flash the firmware. Keep hardware-dependent assumptions documented alongside the design.
