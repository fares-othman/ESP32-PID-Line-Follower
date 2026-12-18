# ESP32 PID Line Follower

A four-motor robot follows a black track by varying the drive on its left and right sides. This repository covers the line-following phase of Team 10’s Modern Control Systems project at Alexandria University.

[![The ESP32 car on the test track](videos/demo.jpg)](videos/ESP32-Line-Follower.mp4)

[**Watch the 33-second demo**](videos/ESP32-Line-Follower.mp4) · Four camera views · No audio

## How the car steers

Every 10 ms, the ESP32 samples three reflectance channels. Calibration maps each reading to darkness. The controller estimates how far the line is from the center, then adds a steering correction to one side and subtracts it from the other. A limit on the integral term and a filter on the derivative term help control the response. The firmware stops the motors if the line remains lost for more than 600 ms.

## Try the firmware

1. Check the [wiring diagram](docs/Wiring_Diagram.pdf) and pin definitions in [code.ino](code/code.ino) before connecting the ESP32, three-channel IR module and H-bridge.
2. Open the sketch in Arduino IDE with ESP32 board support installed. **The supplied sketch enables automatic motion after a three-second delay with valid calibration.** Set `AUTO_START` to `false` before uploading for bench tests. Keep the wheels off the ground for the first check.
3. Open Serial Monitor at 115200 baud with newline enabled. Send `c` and sweep all three channels across the line and background during calibration.
4. Place the car on the track. Send `r` to run and `s` to stop. While idle, send `d` to export the log before starting another run. Use `?` for the command list.

The sketch starts at **Kp = 50, Ki = 10, Kd = 2** and a base PWM command of 85. Adjust one gain at a time with commands such as `kp=50`. The PWM values describe motor commands, not measured wheel speeds.

## Compare controller settings

From the [MATLAB folder](MATLAB), run `LineFollowerPID` to simulate a straight section, a 90° bend and a second straight. To analyze measured data, save the CSV portion of a serial dump as `lap.csv` and run `LineFollowerPID('lap.csv')`. Output goes to `PID_results/`. The video shows the physical car. The simulated curves are separate from measured lap data.

## Design files

- [Project report](docs/Report.pdf) and [control flowchart](docs/Flowchart.pdf)
- [Controller parameters](MATLAB/PID_Controller_Parameters.pdf) and [MATLAB source](MATLAB/LineFollowerPID.m)
- [Fritzing wiring project](design/LineFollower.fzz)
- [Proteus schematic](design/LineFollower.pdf) and [editable project](design/LineFollower.pdsprj)

The Proteus project documents the circuit. The sensor symbol does not provide a full line-tracking simulation. Build artifacts are excluded. If Proteus asks for a firmware image, export the compiled binary from Arduino IDE and update the local file reference.
