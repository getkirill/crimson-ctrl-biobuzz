package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;

@Autonomous(name = "Blue Leave Park", group = "Auto")
public class BlueAuto extends OpMode {
    private static final double DRIVE_SPEED = 0.6;
    private static final double DRIVE_SECONDS = 1.0;

    private Mecanum _drivetrain;
    private final ElapsedTime _timer = new ElapsedTime();

    @Override
    public void init() {
        _drivetrain = new Mecanum(hardwareMap, hardwareMap.get(IMU.class, "imu"));
    }

    @Override
    public void start() {
        _timer.reset();
    }

    @Override
    public void loop() {
        if (_timer.seconds() < DRIVE_SECONDS) {
            _drivetrain.Drive(DRIVE_SPEED, 0, 0);
        } else {
            _drivetrain.Drive(0, 0, 0);
        }

        telemetry.addData("[auto] forward in", _drivetrain.getForwardInches());
        telemetry.addData("[auto] elapsed s", _timer.seconds());
        telemetry.update();
    }
}
