package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;

public class Shooter {

    Servo rightShooterServo;
    DcMotorEx shooterMotor;

    private double _targetRpm = Constants.Shooter.defaultRpm;

    public void init(HardwareMap hardwareMap){
        rightShooterServo = hardwareMap.get(Servo.class, "RSS");

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

//        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        rightShooterServo.setDirection(Servo.Direction.REVERSE);
    }

    public void spinUp(){
        shooterMotor.setVelocity(_targetRpm * 6.0, AngleUnit.DEGREES);
    }

    public void stop(){
        shooterMotor.setPower(0);
    }

    public void reverse(){
        shooterMotor.setPower(-1.0);
    }

    public void bumpRpm(double delta){
        _targetRpm = Math.min(Constants.Shooter.maxRpm, Math.max(0, _targetRpm + delta));
    }

    public double targetRpm(){
        return _targetRpm;
    }

    public double rpm(){
        return shooterMotor.getVelocity(AngleUnit.DEGREES) / 6.0;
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
}
