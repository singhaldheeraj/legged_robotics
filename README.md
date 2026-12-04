# legged_robotics

This repository is an attempt to work toward legged robotics project

# Arduino Servo Controller (up to 6 servos)

```
Arduino/ServoController/ServoController.ino   Arduino sketch
Python/servo_gui.py                           Basic Tkinter GUI
Python/run_servo_gui.bat                      Double-click to start the GUI
MATLAB/servo_*.m                              MATLAB functions + servo_demo.m
RobotLegController/robot_leg_controller.m      MATLAB 2R leg simulation and control
```

## Serial protocol (default 115200 baud)

| Command                                                                                      | Meaning                                                                                               |
| -------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `$SERVO,AAAA,BBBB,CCCC,DDDD,EEEE,FFFF,END#`                                                | Pulse width (µs, decimal) for servo 1..6. `0000` = do not drive that servo. Valid range 500..2500. |
| `$STOP#` | Stop driving all servos (free). Control resumes on the next `$SERVO` command. |                                                                                                       |

Replies: `READY,WAITING_FOR_COMMAND`, `OK,SERVO,...`, `OK,STOP`, `ERR,<reason>`.
A newline can be used instead of `#`.

**Power-up protection:** the servos are not attached (no pulses) until the first valid `$SERVO` command.

## Arduino

Open `ServoController.ino` in the Arduino IDE, edit `BAUD_RATE`, the `SERVOx_PIN` values
(default pins 3, 5, 6, 9, 10, 11) and `PULSE_MIN_US`/`PULSE_MAX_US`, then upload.
Power the servos from a separate 5–6 V supply with a common GND.

## Python GUI

Double-click `Python/run_servo_gui.bat` (installs `pyserial` automatically if missing).
Select port and baud (default 115200), Connect, move the sliders, press **Send**
(or tick **Live send**). Untick a servo to send `0000` for it. **STOP** sends `$STOP#`.
Defaults are at the top of `servo_gui.py`.

## MATLAB (R2026b)

Edit `PORT`/`BAUD` in `MATLAB/servo_demo.m` and run it. Functions:

- `srv = servo_connect(port, baud)` – open port, holds safety settings (`minUs`, `maxUs`, `homeUs`, `maxStepUs`, `stepDelay`)
- `srv = servo_home(srv)` – first command; asks for confirmation, drives to `homeUs`
- `srv = servo_move(srv, target)` – ramped, speed-limited, clamped move (`NaN` = keep, `0` = release)
- `srv = servo_stop(srv)` – sends `$STOP#`; `servo_home` is required again afterwards
- `servo_disconnect(srv)` – close port

## Robot leg controller

Open `RobotLegController` in MATLAB and run `robot_leg_controller`:

1. The robot is drawn and its DH table is printed.
2. Choose Circle, Horizontal line, Vertical line, Semicircle, or Triangle and generate its points.
3. Follow the path to animate the leg and, when enabled, control the servos.

Hardware is off by default. Configure and confirm servo calibration in
`leg_config.m` before enabling it.
