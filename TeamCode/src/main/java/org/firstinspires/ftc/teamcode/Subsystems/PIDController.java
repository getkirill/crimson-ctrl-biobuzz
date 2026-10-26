package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PIDController {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;
    ElapsedTime timer;

    double accumulatedError = 0.0;
    double lastError = 0.0;
    double lastTimeSeconds = 0.0;

    public PIDController(double kP, double kI, double kD, ElapsedTime timer) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.timer = timer;
    }

    public double calculate(double setPoint, double actualPoint){
        double deltaTime = timer.seconds() - lastTimeSeconds;
        double error = setPoint - actualPoint;
        accumulatedError += error * deltaTime;
        double p = error * kP;
        double i = accumulatedError * kI;
        double d = ((error - lastError) / deltaTime) * kD;
        lastError = error;
        lastTimeSeconds = timer.seconds();
        return p + i + d;
    }
}
