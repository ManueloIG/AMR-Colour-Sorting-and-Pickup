# Autonomous Mobile Robot for Colour Sorting and Pickup

An Arduino based mobile robot prototype that detects nearby objects, classifies them by colour, picks them up with a servo driven arm and gripper, and navigates to a colour specific drop location.

## Project at a glance

The prototype combines mobile robotics, embedded control, proximity sensing, colour classification, and a mechanical pickup mechanism. The project report describes a forward search cycle, object detection at a nominal 10 cm threshold, colour classification, timed navigation to a designated bin, object release, and a return to searching.

The project was completed by Emmanuel Ifeka and Kamilu Adamu Sulaiman as a Mechatronics Engineering project at Bayero University, Kano. The full academic report is included in this folder.

## Prototype

![Robot detecting an object](images/robot-object-detection.png)

![Robot during a pickup test](images/robot-pickup-test.png)

![Electronics and chassis detail](images/robot-electronics-detail.png)

## System components

The report describes these main subsystems:

- Arduino Uno microcontroller
- Differential drive chassis with DC geared motors
- L298N dual H bridge motor driver
- HC-SR04 ultrasonic proximity sensor
- Colour sensor
- Two servo motors for the arm and parallel jaw gripper
- Locally fabricated chassis and arm structure

The Arduino sketch uses timed motor movements to route red, green, and blue objects toward different drop locations. The arm and gripper are actuated through programmed servo sequences.

## Software

The main sketch is [amr_colour_sorting.ino](amr_colour_sorting.ino). It includes functions for distance measurement, colour reading, motor control, object sorting, and returning to the search area.

### Arduino libraries

Install these libraries through the Arduino IDE Library Manager:

- Servo
- Adafruit TCS34725
- Adafruit BusIO (dependency of the Adafruit sensor library)

Open the sketch in Arduino IDE, select the board and port matching your hardware, confirm the wiring and sensor model, then upload.

## Important hardware and code discrepancy

The report describes a **TCS3200** colour sensor, while the supplied sketch includes the **Adafruit_TCS34725** library and reads RGBC values over I²C. It also declares TCS3200-style pins, but the active colour-reading function does not use them. Confirm which sensor is installed on the robot and align the report, wiring, and code before reproducing the build.

The sketch maps ENB to A2 for analogWrite; check that this pin provides PWM on the exact Arduino board used. The ultrasonic pulseIn call has no timeout, so a missing echo may pause the control loop.

## Repository contents

- Project-Report.pdf — full academic project report
- amr_colour_sorting.ino — supplied Arduino sketch
- images/ — prototype and test photos

## Scope and attribution

This is an academic prototype tested in a controlled environment, as described in the report. The timed navigation values depend on the robot, floor, battery, and test setup; this README does not claim industrial performance or quantified sorting accuracy.

The report and sketch are included as supplied. Please retain the authorship and university attribution if you redistribute or adapt them.
