package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.nav.Navigation;

public class Mecanum{

    DcMotor FrontLeftMotor;
    DcMotor FrontRightMotor;
    DcMotor BackLeftMotor;
    DcMotor BackRightMotor;

    double FLpower;
    double FRpower;
    double BLpower;
    double BRpower;

    double theta;
    double distance;
    double newForwards;
    double newStrafe;

    private final Navigation _navigation;
    ImuOrientationOnRobot Orientation;

    private int _lastFL;
    private int _lastFR;
    private int _lastBL;
    private int _lastBR;

    public Mecanum(HardwareMap hardwareMap, Navigation navigation){
        FrontLeftMotor = hardwareMap.get(DcMotor.class, "FL");
        FrontRightMotor = hardwareMap.get(DcMotor.class, "FR");
        BackLeftMotor = hardwareMap.get(DcMotor.class, "BL");
        BackRightMotor = hardwareMap.get(DcMotor.class, "BR");

        FrontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        FrontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        _navigation = navigation;

        _lastFL = FrontLeftMotor.getCurrentPosition();
        _lastFR = FrontRightMotor.getCurrentPosition();
        _lastBL = BackLeftMotor.getCurrentPosition();
        _lastBR = BackRightMotor.getCurrentPosition();
    }

    public void tick() {
        int fl = FrontLeftMotor.getCurrentPosition();
        int fr = FrontRightMotor.getCurrentPosition();
        int bl = BackLeftMotor.getCurrentPosition();
        int br = BackRightMotor.getCurrentPosition();

        double dFL = fl - _lastFL;
        double dFR = fr - _lastFR;
        double dBL = bl - _lastBL;
        double dBR = br - _lastBR;

        _lastFL = fl;
        _lastFR = fr;
        _lastBL = bl;
        _lastBR = br;

        double ticksPerInch = Constants.Drivetrain.TicksPerInch;
        double forwardIn = (dFL + dFR + dBL + dBR) / 4.0 / ticksPerInch;
        double strafeIn = (dFL + dBR - dFR - dBL) / 4.0 / ticksPerInch;

        _navigation.submitOdometry(forwardIn, strafeIn);
    }
    public double getYawRadians(){
        return _navigation.getRotation(AngleUnit.RADIANS);
    }

    public double getYawDegrees(){
        return _navigation.getRotation(AngleUnit.DEGREES);
    }

    public void resetYaw(){
        _navigation.resetImu();
    }

    public void Drive(double forwards, double strafe, double rotation){
        FLpower = forwards + strafe + rotation;
        FRpower = forwards - strafe - rotation;
        BLpower = forwards - strafe + rotation;
        BRpower = forwards + strafe - rotation;

        double maxPower = Constants.Drivetrain.MaxPower;
        double maxSpeed = Constants.Drivetrain.MaxSpeed;

        maxPower = Math.max(maxPower, Math.abs(FLpower));
        maxPower = Math.max(maxPower, Math.abs(FRpower));
        maxPower = Math.max(maxPower, Math.abs(BLpower));
        maxPower = Math.max(maxPower, Math.abs(BRpower));

        FrontLeftMotor.setPower(maxSpeed * (FLpower / maxPower));
        FrontRightMotor.setPower(maxSpeed * (FRpower / maxPower));
        BackLeftMotor.setPower(maxSpeed * (BLpower / maxPower));
        BackRightMotor.setPower(maxSpeed * (BRpower / maxPower));
    }

    public void FieldRelative(double forwards, double strafe, double rotation){
        theta = Math.atan2(forwards, strafe);

        distance = Math.hypot(strafe, forwards);

        theta = AngleUnit.normalizeRadians(theta - getYawRadians());

        newForwards = distance * Math.sin(theta);
        newStrafe = distance * Math.cos(theta);

        Drive(newForwards, newStrafe, rotation);

    /* First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        Drive(newForward, newRight, rotate);*/

    }
}