Event-Triggered Prosthetic Ankle
A biomechatronics bench prototype that uses foot loading to start motion, toe clearance to trigger return, and ankle-angle feedback to correct the motor position. The assembly was designed in SOLIDWORKS, fabricated with 3D-printed parts, and controlled by an ESP32.

Engineering report · Prototype walkthrough
How it works
1. Detect loading. The force-sensitive resistor (FSR) under the forefoot detects a press. The team chose pressure as the trigger after observing that the constrained mechanism could accept load before the ankle had rotated appreciably.
2. Contract and hold. A stepper turns a lead screw and shortens the rear actuator by a nominal 20 mm. The heel-side linkage rotates the foot about the ankle pivot. Coil springs provide passive compliance.
3. Detect clearance and return. While holding, the controller waits for two consecutive valid, fresh toe readings of at least 50 mm. The heel sensor is monitored alongside the toe sensor. The actuator then extends toward home at 50% of the configured speed and 40% of the configured acceleration.
4. Trim and re-arm. One IMU on the shank and one on the foot estimate the angle about the calibrated hinge axis. A complementary filter uses a 0.35 s time constant. PI control trims position during hold and at home, with a 90° neutral reference, a 1° deadband, and a ±2 mm trim limit. After a confirmed release, the controller waits for the next press.
The PI gains are 0.15 mm/° proportional and 0.05 mm/(°·s) integral. The FSR thresholds are relative to calibrated unloaded and loaded readings. Press requires at least 55% for 10 ms, and release requires at most 45% for 40 ms.
Hardware and pin map
Component or signal	ESP32 connection
Stepper driver STEP and DIR	GPIO26 and GPIO27
Driver SLP/RST	GPIO32, HIGH to wake
Driver FLT	GPIO4, active low when connected
Forefoot FSR divider	GPIO34
Shared I²C bus	GPIO21 SDA, GPIO22 SCL
Foot and shank MPU-6050 IMUs	I²C addresses 0x68 and 0x69
Toe VL53L0X	GPIO25 XSHUT, I²C address 0x30
Heel VL53L0X	GPIO33 XSHUT, I²C address 0x31


The sketch controls a STEP/DIR driver with a separate motor supply. Match the wiring and current limit to the actual driver and motor on the fixture.
Firmware setup and calibration
Open the final sketch in Arduino IDE with ESP32 board support. Install AccelStepper and Adafruit VL53L0X, select the correct board and port, and upload. Open Serial Monitor at 115200 baud with a newline terminator. Commission the prototype on a supported, unloaded bench fixture with the mechanism clear to move.
1. Put the actuator at its marked physical home. Send home to zero the pulse counter, then send zero with the assembly still and the FSR released.
2. Tilt the entire assembly while holding the ankle angle fixed and send axis. Move to the open calibration pose, hold it still, send open, then return to marked home.
3. Send wake, then load to prepare the FSR calibration. Apply pressure and send load again to capture the loaded reading. Release the pad.
4. Send j for a 100-pulse jog. Measure the travel and enter contracted <mm> or extended <mm> according to the observed direction.
5. After the return, send test. Respond yes if the actuator contracts or wrong if it extends, then repeat the test if required. Set target <deg> in the verified contraction direction, send save to store calibration in flash, then send arm.
Use status to check angle, calibration, driver state, and range validity. Use plot to stream angle, target, FSR, toe and heel range, trim, and estimated motor position. Send quiet to stop plotting, off to stop motion, and sleep to de-energize the driver. The driver starts asleep. After a restart, put the fixture at marked home and register it before waking and arming.
Suggested repository layout
Folder	What belongs there
firmware/	The final ESP32 sketch and any archived test sketches
cad/	SOLIDWORKS assembly and parts, plus printable exports
electronics/	Wiring schematic, pin map, and bill of materials
docs/	Engineering report, calibration notes, and test records
media/	Prototype photos and links to demonstration footage


Validation and limitations
Bench testing demonstrated fingertip-triggered actuator motion and a toe-clearance return. The side-by-side demonstration with an intact foot was a qualitative comparison. The project remains a bench prototype.

The stepper position channel, MotorEst_mm, comes from software step counts. Physical travel can differ if the drive slips, backdrives, or misses steps. The controller stops active motion on lost IMU feedback, an angle outside its configured safety window, or an asserted driver fault when FLT is wired. The engineering report records the observed give-way under load and the slower return profile introduced after home overshoot. Measured rise time, overshoot, steady-state error, synchronized FSR-versus-gyro timing, and loaded gait performance remain open verification items.
