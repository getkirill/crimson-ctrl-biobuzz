package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;

@Autonomous(name = "Blue Leave Park", group = "Auto")
public class BlueAuto extends OpMode {
    private static final double LEAVE_IN = 6;
    private static final double PARK_IN = 15;
    private static final double LANE_SIGN = 1;
    private static final double DRIVE_SPEED = 0.6;
    private static final double DEADLINE_SECONDS = 20;

    private Mecanum _drivetrain;
    private final ElapsedTime _timer = new ElapsedTime();

    @Override
    public void init() {
        _drivetrain = new Mecanum(hardwareMap, hardwareMap.get(IMU.class, "imu"));
    }

    @Override
    public void loop() {
        boolean leaving = _drivetrain.getForwardInches() < LEAVE_IN;
        boolean parking = LANE_SIGN * _drivetrain.getStrafeInches() < PARK_IN;

        if (_timer.seconds() > DEADLINE_SECONDS) {
            _drivetrain.Drive(0, 0, 0);
        } else if (leaving) {
            _drivetrain.Drive(DRIVE_SPEED, 0, 0);
        } else if (parking) {
            _drivetrain.Drive(0, DRIVE_SPEED * LANE_SIGN, 0);
        } else {
            _drivetrain.Drive(0, 0, 0);
        }

        telemetry.addData("[auto] forward in", _drivetrain.getForwardInches());
        telemetry.addData("[auto] strafe in", _drivetrain.getStrafeInches());
        telemetry.addData("[auto] elapsed s", _timer.seconds());
        telemetry.update();
    }
}
