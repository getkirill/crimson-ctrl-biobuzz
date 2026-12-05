package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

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

    private final IMU _imu;
    private final Navigation _navigation;

    private int _lastFL;
    private int _lastFR;
    private int _lastBL;
    private int _lastBR;

    private int _baseFL;
    private int _baseFR;
    private int _baseBL;
    private int _baseBR;

    public Mecanum(HardwareMap hardwareMap, IMU imu){
        this(hardwareMap, imu, null);
    }

    public Mecanum(HardwareMap hardwareMap, IMU imu, Navigation navigation){
        FrontLeftMotor = hardwareMap.get(DcMotor.class, "FL");
        FrontRightMotor = hardwareMap.get(DcMotor.class, "FR");
        BackLeftMotor = hardwareMap.get(DcMotor.class, "BL");
        BackRightMotor = hardwareMap.get(DcMotor.class, "BR");

        FrontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        BackRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        FrontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        _imu = imu;
        _navigation = navigation;

        _imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));

        _lastFL = FrontLeftMotor.getCurrentPosition();
        _lastFR = FrontRightMotor.getCurrentPosition();
        _lastBL = BackLeftMotor.getCurrentPosition();
        _lastBR = BackRightMotor.getCurrentPosition();

        _baseFL = _lastFL;
        _baseFR = _lastFR;
        _baseBL = _lastBL;
        _baseBR = _lastBR;
    }

    public double getYawRadians(){
        return AngleUnit.normalizeRadians(
                _imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }

    public double getYawDegrees(){
        return AngleUnit.DEGREES.fromRadians(getYawRadians());
    }

    public void resetYaw(){
        _imu.resetYaw();
    }

    public double getForwardInches(){
        return ((FrontLeftMotor.getCurrentPosition() - _baseFL)
                + (FrontRightMotor.getCurrentPosition() - _baseFR)
                + (BackLeftMotor.getCurrentPosition() - _baseBL)
                + (BackRightMotor.getCurrentPosition() - _baseBR))
                / 4.0 / Constants.Drivetrain.TicksPerInch;
    }

    public double getStrafeInches(){
        return ((FrontLeftMotor.getCurrentPosition() - _baseFL)
                + (BackRightMotor.getCurrentPosition() - _baseBR)
                - (FrontRightMotor.getCurrentPosition() - _baseFR)
                - (BackLeftMotor.getCurrentPosition() - _baseBL))
                / 4.0 / Constants.Drivetrain.TicksPerInch;
    }

    public double[] getWheelPowers(){
        return new double[]{
                FrontLeftMotor.getPower(),
                FrontRightMotor.getPower(),
                BackLeftMotor.getPower(),
                BackRightMotor.getPower()
        };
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
    }
}
