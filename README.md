# 11612 Crimson ctrl - FTC Biobuzz robot code

Source code for robot "firmware".

Team code lives in
[`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode). Remaining scatter files are almost certainly SDK code.

## OpModes

- [`Main.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Main.java) - teleop for human operators
- [`LeaveAuto.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/LeaveAuto.java) - simplified autonomous mode

Camera-based autonomous navigation was developed but not fully tested or used in competition. A simpler timed autonomous mode was used instead.

## Components

| Component | Files | Role |
| --- | --- | --- |
| Drivetrain | [`Subsystems/Mecanum.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Mecanum.java) | Adaptation of SDK mecanum example |
| Shooter | [`Subsystems/Shooter.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Shooter.java) | Flywheel shooter with bumper trim control |
| Intake | [`Subsystems/Intake.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Intake.java) | Intake control |
| Navigation | [`Subsystems/nav/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/nav) | `Navigation`, `AutoMecanum`, `Pathfinder` - unused subsystems planned to be used for autonomous and meant for locating and moving the robot around the field using AprilTags and IMU readings. |
| Vision | [`Subsystems/Vision.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Subsystems/Vision.java) | Encapsulation of AprilTag-related facilities |
| Camera calibration | [`opencv_test.py`](opencv_test.py) (in root directory) | Python OpenCV colored contour detection prototype and calibration script for camera game element vision |

## Licensing

Team code is redistributable under the terms of [Zero-clause BSD license](LICENSE).

SDK is redistributed under the terms of [BSD 3-Clause Clear License](LICENSE_SDK). &copy; 2026 FIRST, all rights reserved.
