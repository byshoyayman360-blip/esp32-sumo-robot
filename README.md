# ESP32 sumo robot firmware

Autonomous sumo-robot firmware for a 38-pin ESP32 development board, written in
Arduino C++ for the ESP32 Arduino core.

The robot looks for an opponent with four ultrasonic rangefinders, drives at it,
pushes, and keeps itself inside the ring with four IR edge sensors. It stops
itself if a sensor fails or the main loop overruns.

**Status:** this firmware compiles clean and has been run in a software model of
the ring only. It has not been run on the physical robot yet. The model imitates
the sensors and the ring, not the motors, the floor or the opponent, so treat any
result from it as indicative, not as a measured performance figure.

## Hardware

- ESP32 38-pin dev board
- 2x 25GA370 DC gear motors, 12 V, 130 rpm
- L298N dual H-bridge motor driver
- 4x HC-SR04 ultrasonic rangefinders (front, right, rear, left)
- 4x TCRT5000 IR edge sensors (front-left, front-right, rear-left, rear-right)
- 3S 18650 pack with BMS, LM2596 buck converter for the logic supply

## Pin map

| Function | GPIO |
| --- | --- |
| Ultrasonic front TRIG / ECHO | 32 / 36 |
| Ultrasonic right TRIG / ECHO | 33 / 39 |
| Ultrasonic rear TRIG / ECHO | 26 / 35 |
| Ultrasonic left TRIG / ECHO | 25 / 34 |
| Motor A enable / IN1 / IN2 (left) | 23 / 22 / 21 |
| Motor B enable / IN3 / IN4 (right) | 17 / 19 / 18 |
| Edge front-left | 27 |
| Edge front-right | 13 |
| Edge rear-left | 16 |
| Edge rear-right | 4 |

The echo pins sit on GPIO 34-36 and 39, which are input-only on the ESP32, so
they are used for ECHO and never driven. The edge sensors are read with the
internal pull-ups.

## Behaviour

The firmware is a flat state machine:

`SEARCH -> TRACK -> FLANK / COUNTER -> PUSH`, with `ESCAPE` for the ring edge and
`SAFE_STOP` for faults.

- **Edge sensing.** Each edge sensor must read over the line continuously for a
  set time before it counts, and a sensor that chatters is forced active. A real
  edge starts an escape that reverses and turns away from the side that saw it.
- **Range sensing.** The four rangefinders are pinged in turn, one at a time, and
  each reading is a median of the last three. A sensor that misses several pings
  in a row is marked unusable, and a missing reading is treated as danger rather
  than as clear space.
- **Pushing.** PUSH holds for a short time after the last valid front reading,
  because the HC-SR04 has a dead zone below about 3 cm and the echo disappears
  exactly while the robot is touching the opponent.
- **Motor drive.** Duty is ramped in time instead of stepping straight to the
  target, and the loop is watched: if it overruns for several passes the robot
  stops itself.

Motors are disabled from power-on until the robot is armed.

## Serial console (115200 baud)

Single-key commands:

| Key | Action |
| --- | --- |
| `C` | Capture the edge baseline. Robot must be on the ring surface, not armed. |
| `T` | Range self-test. Hold a flat target 20-30 cm from each sensor. |
| `D` | Toggle periodic diagnostics. |
| `A` | Arm (refused until `C` and `T` have passed). |
| `S` | Stop and disarm. |
| `P` | Print the current state once. |

Telemetry is one CSV line every 100 ms:

```
millis,state,edgeFL,edgeFR,edgeRL,edgeRR,cmFront,cmRight,cmRear,cmLeft
```

Lines starting with `#` are messages, not data. A distance of `0` means that
sensor has no fresh reading.

Start-up order matters: place the robot on the ring, send `C`, then `T`, then `A`.

## Build and flash

The Arduino tools require the sketch folder name to match the `.ino` file name, so
clone into a folder called `sumo_robot_v7`:

```bash
git clone https://github.com/byshoyayman360-blip/esp32-sumo-robot.git sumo_robot_v7
cd sumo_robot_v7
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:esp32 .
arduino-cli upload  --fqbn esp32:esp32:esp32 --port /dev/ttyUSB0 .
```

If you downloaded the ZIP instead of cloning, rename the extracted folder (for
example `esp32-sumo-robot-main`) to `sumo_robot_v7` before building.

With the Arduino IDE: install the `esp32` board package, open
`sumo_robot_v7.ino`, select **ESP32 Dev Module** and upload. If the IDE offers to
move the file into a folder named `sumo_robot_v7`, accept. No libraries beyond
the ESP32 core are needed.

## Files

- `sumo_robot_v7.ino` - the firmware.
