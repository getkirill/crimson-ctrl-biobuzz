package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.teamcode.Subsystems.nav.AutoMecanum;
import org.firstinspires.ftc.teamcode.Subsystems.nav.Navigation;
import org.firstinspires.ftc.teamcode.Subsystems.nav.Pathfinder;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.IMU;

@TeleOp
public class Main extends OpMode {
    Mecanum drivetrain;
    Shooter shooter = new Shooter();
    Vision vision;
    Navigation navigation;
    AutoMecanum autoMecanum;
    Pathfinder pathfinder;
    Intake intake = new Intake();
    double forwards;
    double strafe;
    double rotation;

    boolean resetYaw;

    boolean pollenPosition;

    boolean nectorPosition;


    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        // vision = new Vision(hardwareMap.get(WebcamName.class, "camera"));
        // navigation = new Navigation(vision, hardwareMap.get(IMU.class, "imu"));
        drivetrain = new Mecanum(hardwareMap, hardwareMap.get(IMU.class, "imu"));
        shooter.init(hardwareMap);
        // autoMecanum = new AutoMecanum(drivetrain, navigation);
        // pathfinder = new Pathfinder(navigation, autoMecanum);
        intake.init(hardwareMap);
    }

    @Override
    public void loop() {
        //Driver gamepad
        forwards = gamepad1.left_stick_y;
        strafe = -gamepad1.left_stick_x;
        rotation = gamepad1.right_stick_x;

        //Driver buttons
        resetYaw = gamepad1.left_bumper;

        //Operator buttons
        pollenPosition = gamepad2.y;
        nectorPosition = gamepad2.a;

        boolean shouldGrab = gamepad2.left_trigger_pressed;
        float bothStick = gamepad2.left_stick_y;
        boolean shouldPush = gamepad2.right_trigger_pressed;
        // priority system for the intake so that buttons override the stick for intake control
        if (shouldGrab){
        intake.grab(shouldGrab);
        }
        else if (shouldPush) {
            intake.push(shouldPush);

        }
        else{
            intake.both(bothStick);
        }

        if (resetYaw) {
            drivetrain.resetYaw();
        }

        boolean shouldRobotRelative = gamepad1.left_trigger_pressed;
        if (shouldRobotRelative) {
            drivetrain.Drive(forwards, strafe, rotation);
        } else {
            drivetrain.FieldRelative(forwards, strafe, rotation);
        }

        if (pollenPosition) {
            shooter.pollenPosition();
        } else if (nectorPosition) {
            shooter.nectorPosition();
        }

        boolean shouldYeet = gamepad2.x;

        shooter.shoot(shouldYeet);

        // drivetrain.tick();
        // navigation.tick();
        // pathfinder.tick();

        telemetry.addData("Forwards: ", forwards);
        telemetry.addData("Strafe: ", strafe);
        telemetry.addData("Rotation: ", rotation);
        telemetry.addData("Yaw(Degree): ", drivetrain.getYawDegrees());

        telemetry.addData("Right Servo Position: ", shooter.rightServoPosition());
        telemetry.addData("Current speed rpm: ", shooter.getSpeed(AngleUnit.DEGREES) / 360. / 60.);
        telemetry.addData("Target power: ", shooter.targetPower(shouldYeet));

        // navigation.submitTelemetry(telemetry);
        // pathfinder.submitTelemetry(telemetry);

        telemetry.update();
    }
}