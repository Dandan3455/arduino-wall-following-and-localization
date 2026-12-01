# Arduino Autonomous Mobile Robot

This project was developed for CPS607 (Autonomous Mobile Robotics). We used the same differential-drive robot for two experiments. In the first, the robot used ultrasonic feedback to follow a wall and negotiate corners. In the second, it used wall features in a known arena to determine its pose and visit three waypoints.

## File Structure

```text
.
├── README.md
├── .gitignore
├── images/
│   ├── wall-following-course.png
│   └── localization-waypoints.png
├── wall_following/
│   └── wall_following.ino   # Wall following and corner handling
├── kidnapped_robot_problem/
│   └── kidnapped_robot_problem.ino  # Initial localization and waypoint navigation
├── test_straight/
│   └── test_straight.ino   # Straight driving, turning, and motor PWM calibration
├── test_ir_color/
│   └── test_ir_color.ino   # Wall color and floor tape detection
└── test_sensors/
    └── test_sensors.ino    # Range checks for all three ultrasonic sensors
```

## Wall Following

Arduino sketch: [wall_following.ino](wall_following/wall_following.ino)

![Wall-following course with changes in wall slope and two 90-degree corners](images/wall-following-course.png)

*Source: CPS607 Wall Following assignment handout, Figure 1.*

The robot follows the wall on its right at a target distance of 15 cm. It triggers the three ultrasonic sensors one at a time to reduce crosstalk. The sketch reads echoes without blocking and smooths the distance measurements with a three-sample median filter and a low-pass filter.

- **Distance and heading estimation.** The controller estimates the heading error from the difference between the front-right and rear-right readings and the spacing between the sensors. It projects the mean of those readings onto the wall normal to estimate the perpendicular distance.
- **Closed-loop steering.** A PI controller corrects the distance error, and proportional feedback corrects the heading error. The sketch converts the combined steering command into adjustments to the left and right motor PWM.
- **Corner handling.** A finite-state machine finds the wall, follows it, verifies corners, and realigns after turns. Repeated close readings ahead trigger a check for a left turn. If the front-right sensor loses the wall and the path ahead is clear, the robot makes a small probing turn to distinguish an angled wall from an outside corner that requires a right turn.

### Sensors

| Sensor | Role |
| --- | --- |
| Front ultrasonic | Measures the distance to the wall ahead, helps confirm left turns, and keeps the robot from getting too close to the front wall while searching or realigning. |
| Front-right ultrasonic | Works with the rear-right sensor to estimate distance and heading relative to the wall. Repeated loss of the side-wall echo triggers a corner check. |
| Rear-right ultrasonic | Measures the side distance at the back of the robot. Comparing it with the front-right reading shows how far the robot is from parallel to the wall. |
| Downward-facing infrared | Detects a boundary marker on the floor and triggers a stop. |

## Localization and Waypoint Navigation (The Kidnapped Robot)

Arduino sketch: [kidnapped_robot_problem.ino](kidnapped_robot_problem/kidnapped_robot_problem.ino)

![Localization arena showing the wall colors, coordinate frame, and three waypoints](images/localization-waypoints.png)

*Source: CPS607 Localization assignment handout, Figure 1.*

The robot starts at an unknown position and heading in a 1.5 m × 1.5 m square arena. The colors of all four walls and the coordinates of the three waypoints are known.

- **Identifying the current wall.** The robot rotates to scan its surroundings, approaches the nearest wall, and uses a front-facing infrared sensor to classify it as black or white. It follows that wall to the first corner and reads the color of the next wall. The ordered pair of colors identifies the current wall and the direction of travel on the map.
- **Updating the pose.** The sketch estimates along-wall displacement from elapsed time and estimated speed, then corrects the estimate using front ultrasonic readings near a corner. It combines the along-wall estimate, side distance, heading error, and wall identity to compute the robot's global position and heading.
- **Visiting waypoints.** The robot drives counterclockwise on a path 25 cm from the walls. It uses front range readings to identify two corner waypoints and combines the along-wall estimate with black floor tape to identify the third. It stops for 3.5 seconds at each waypoint. The sketch computes the shortest visit order for the remaining waypoints along this path. During a run, the state machine stops when it detects an unvisited waypoint.

### Sensors

| Sensor | Role |
| --- | --- |
| Front ultrasonic | Finds nearby walls during the startup scan, measures the distance while approaching a wall, and uses close-range readings to correct the position estimate and identify corner waypoints. |
| Front-right and rear-right ultrasonic | Estimate side distance and heading relative to the wall for closed-loop steering, post-turn alignment, and global pose estimation. |
| Front-facing infrared | Samples the digital output several times at a fixed distance to distinguish black from white based on reflectivity. The color sequence of two adjacent walls is used for initial localization. |
| Downward-facing infrared | Detects black floor tape to help confirm the third waypoint. |

## Hardware Tests and Calibration

Each test is a standalone Arduino sketch. Upload the sketch in the Arduino IDE and set the Serial Monitor to **115200 baud**.

- [Drive calibration](test_straight/test_straight.ino) measures straight-line drift, calibrates the timing for 90° turns and 360° scans, and checks the minimum PWM that starts each motor.
- [Infrared sensor test](test_ir_color/test_ir_color.ino) compares the trigger distances for black and white walls and checks whether the downward-facing sensor detects floor tape. The motors stay off while the robot is pushed toward a wall by hand.
- [Ultrasonic range test](test_sensors/test_sensors.ino) keeps the motors off and reports readings from all three sensors, along with the heading error and wall distance calculated from the side readings.

## Hardware and Setup

- Both experiments use a basic Arduino robot car kit with an Arduino board, a two-wheel differential-drive chassis, DC motors, and a motor driver. The ultrasonic and infrared sensors are used for ranging, wall color detection, and floor marker detection.
- Open the corresponding `.ino` file in the Arduino IDE, select the board and serial port, and upload the sketch. Pin assignments, sensor offsets, left and right motor PWM, and turn timings are defined near the top of each sketch and can be adjusted to match the chassis and wiring.

## Issues and Workarounds

- **Straight-line calibration could drift after a pause.** In our tests, a calibrated pair of PWM settings gave more consistent straight-line motion while the robot kept running. After a pause, the robot could veer even with the same settings. We kept the robot running after calibration and proceeded directly to the tests that used those settings. After a longer pause, we checked straight-line motion again and recalibrated as needed.
- **The front ultrasonic sensor was reliable within about 35 cm.** On our robot, readings tended to jump beyond that distance. The localization sketch uses about 35 cm as the trust threshold for front range readings. While following a wall, it estimates displacement from speed and elapsed time, then corrects the estimate with close-range measurements as the robot approaches the wall ahead.
