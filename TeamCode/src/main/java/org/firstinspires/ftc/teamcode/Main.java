package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;

@TeleOp
public class  Main extends OpMode{
    Mecanum drivetrain = new Mecanum();
    double forwards;
    double strafe;
    double rotation;

    boolean resetYaw;

    @Override
    public void init(){
        drivetrain.init(hardwareMap);
    }

    @Override
    public void loop(){
        //Driver gamepad
        forwards = gamepad1.left_stick_y;
        strafe = -gamepad1.left_stick_x;
        rotation = gamepad1.right_stick_x;

        //Driver buttons
        resetYaw = gamepad1.left_bumper;

        if(resetYaw) {
            drivetrain.resetYaw();
        }

        boolean shouldRobotRelative = gamepad1.left_trigger_pressed;
        if(shouldRobotRelative)
            drivetrain.Drive(forwards, strafe, rotation);
        else
            drivetrain.FieldRelative(forwards, strafe, rotation);
        telemetry.addData("Forwards", forwards);
        telemetry.addData("Strafe", strafe);
        telemetry.addData("Rotation", rotation);
        telemetry.addData("IMU yaw ", drivetrain.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        telemetry.update();
    }
}