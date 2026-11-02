package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PIDController {
    double kP;
    double kI;
    double kD;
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

    public double calculate(double setPoint, double actualPoint) {
        double currentTime = timer.seconds();
        double deltaTime = currentTime - lastTimeSeconds;
        if (deltaTime <= 0) {
            return 0;
        }
        double error = setPoint - actualPoint;
        accumulatedError += error * deltaTime;
        accumulatedError = Math.max(-100, Math.min(100, accumulatedError));
        double p = error * kP;
        double i = accumulatedError * kI;
        double d = ((error - lastError) / deltaTime) * kD;
        lastError = error;
        lastTimeSeconds = currentTime;
        return p + i + d;
    }
}
