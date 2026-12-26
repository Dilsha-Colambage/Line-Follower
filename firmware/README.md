# Firmware

This folder is reserved for embedded software. **No source code has been added.** Decide on the controller, language, toolchain, and repository conventions before implementation.

## Planned responsibilities

- Read and calibrate sensors.
- Follow the line and recognize junctions or route markers.
- Detect, pick up, carry, and release the box.
- Navigate the maze and ramp, then stop at the finish.
- Handle startup, safe stopping, and sensor or actuator failures.

## Before implementation

Document the selected hardware and development environment, define interfaces between behavior and hardware drivers, and agree on how to build and flash the firmware. Keep hardware-dependent assumptions documented alongside the design.
