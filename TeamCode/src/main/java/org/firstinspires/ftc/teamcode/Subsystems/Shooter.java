package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;

public class Shooter {

    Servo rightShooterServo;
    Servo leftShooterServo;
    DcMotorEx shooterMotor;
    public void init(HardwareMap hardwareMap){
        rightShooterServo = hardwareMap.get(Servo.class, "RSS");

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

//        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        rightShooterServo.setDirection(Servo.Direction.REVERSE);
    }
    public void shoot(boolean shouldYeet, boolean shouldReverse){
        shooterMotor.setPower(targetPower(shouldYeet, shouldReverse));
    }

    public double targetPower(boolean shouldYeet, boolean shouldReverse) {
        if (shouldReverse) {
            return -1.0;
        }
        return shouldYeet ? 1.0 : 0.0;
    }

    public void nectorPosition(){
        rightShooterServo.setPosition(Constants.Shooter.nectorPosition);
    }

    public void pollenPosition(){
        rightShooterServo.setPosition(Constants.Shooter.pollenPosition);
    }

    public double rightServoPosition(){
        return rightShooterServo.getPosition();
    }


    public double getSpeed(AngleUnit unit) {
        return shooterMotor.getVelocity(unit);
    }
}
