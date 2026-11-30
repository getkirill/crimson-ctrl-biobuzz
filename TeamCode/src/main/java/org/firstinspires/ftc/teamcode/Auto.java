package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.teamcode.Subsystems.nav.AutoMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.nav.Navigation;
import org.firstinspires.ftc.teamcode.Subsystems.nav.Pathfinder;

@Disabled
@Autonomous
public class Auto extends OpMode {
    Mecanum drivetrain;
    Shooter shooter = new Shooter();
    Vision vision;
    Navigation navigation;
    AutoMecanum autoMecanum;
    Pathfinder pathfinder;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        vision = new Vision(hardwareMap.get(WebcamName.class, "camera"));
        navigation = new Navigation(vision, hardwareMap.get(IMU.class, "imu"));
        drivetrain = new Mecanum(hardwareMap, hardwareMap.get(IMU.class, "imu"), navigation);
        shooter.init(hardwareMap);
        autoMecanum = new AutoMecanum(drivetrain, navigation);
        pathfinder = new Pathfinder(navigation, autoMecanum);
    }

    @Override
    public void loop() {

        drivetrain.tick();
        navigation.tick();
        pathfinder.tick();

        telemetry.addData("Yaw(Degree): ", drivetrain.getYawDegrees());

        telemetry.addData("Right Servo Position: ", shooter.rightServoPosition());

        navigation.submitTelemetry(telemetry);
        pathfinder.submitTelemetry(telemetry);

        telemetry.update();
    }
}