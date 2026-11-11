package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    DcMotor IntakeMotor;


    public void init(HardwareMap hardwareMap) {

        IntakeMotor = hardwareMap.get(DcMotorEx.class, "Intake");


    }


    public void grab(boolean shouldGrab) {

        IntakeMotor.setPower(1);

    }
    public void push(boolean shouldPush) {

        IntakeMotor.setPower(-1);

    }
    // stick control for the intake
    public void both(float bothStick){

        IntakeMotor.setPower(bothStick);
    }
    }











