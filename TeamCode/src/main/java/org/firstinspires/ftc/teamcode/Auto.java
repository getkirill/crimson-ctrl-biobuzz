package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;

@Autonomous
public class Auto extends OpMode {
    Mecanum drivetrain;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        drivetrain = new Mecanum(hardwareMap, hardwareMap.get(IMU.class, "imu"));
    }

    @Override
    public void loop() {
        telemetry.update();

        telemetry.addData("Heading [°]: ", drivetrain.getYawDegrees());

    }
}