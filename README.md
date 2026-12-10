# Joystick-controlled robotic arm

Two-mode firmware for the described NodeMCU ESP8266 V3, PCA9685, two-axis joystick, and four-servo arm:

| Mode | X axis | Y axis |
|---|---|---|
| 1 — Arm positioning (startup mode) | Base, PCA9685 CH0 | Shoulder, CH1 |
| 2 — Arm manipulation | Elbow, CH2 | Gripper, CH3 |

A debounced short press on the joystick button toggles modes. After each switch, both joystick axes must return to their calibrated center before movement resumes. Axis displacement drives smooth speed-proportional angle changes; each servo has independent software angle, pulse, home, and speed settings. PCA9685 writes are sent only when the commanded pulse changes.

## Hardware and library assumptions

- NodeMCU ESP8266 V3
- PCA9685 I2C address defaults to `0x40`
- Joystick external ADC is implemented as an **ADS1115-specific template** at address `0x48`; the physical ADC model was not identified. Verify it is actually an ADS1115 before uploading.
- PCA9685 and ADS1115 share I2C: SDA `D2`, SCL `D1`
- Joystick X/Y connect to ADS1115 inputs A0/A1. Power the joystick and ADC from a compatible 3.3 V supply and keep analog inputs within the ADC supply range.
- Joystick button defaults to `D5` with `INPUT_PULLUP`; change the configured pin if it is wired elsewhere.
- Install Adafruit PWM Servo Driver and Adafruit ADS1X15 libraries.

## Required servo calibration

The code intentionally does not start the PCA9685 outputs until every channel is configured in `robotic_arm.ino`. Set each `kServoSettings` entry independently:

- Minimum and maximum safe angle
- Home angle
- Maximum movement speed in degrees per second
- Minimum and maximum pulse width in microseconds
- Direction (`1` or `-1`)

Measure the safe range for each servo/arm joint; do not copy one channel's range to another. Set a narrow, low-force range for the gripper. Ensure the arm is physically at the configured home position before startup; the firmware has no position feedback and cannot know where an unpowered servo is. The current angle values are commanded positions held in RAM, not encoder measurements.

The center of both joystick axes is averaged at boot, so leave the joystick released during startup. The ADC model, button pin, I2C addresses, servo calibrations, and joystick supply/wiring must be verified before powering servos.

## Build and status

Open `robotic_arm.ino` in Arduino IDE, select the NodeMCU ESP8266 V3 board, install the two libraries, and compile/upload after filling the calibration entries. Serial output at 115200 baud reports the active mode, active channel pair, and all four commanded positions.

There is no browser-based arm-control interface in this project folder, so this implementation reports status over Serial and does not create an unconnected web UI. Servo movement is not sent over Wi-Fi.

Use an external supply sized for servo stall current; do not power the four servos from the NodeMCU or PCA9685 logic supply. Test with the arm unloaded and keep a physical power disconnect available.
