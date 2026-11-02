package org.firstinspires.ftc.teamcode;

public class Constants{
    public static class Drivetrain{
        public static final double MaxSpeed = 0.1;
        public static final double MaxPower = 1;
    }

    public static class Shooter{
        public static final double pollenPosition = 0.3;
        public static final double nectorPosition = 0;

        public static final double kP = Math.pow(2., -1.);
        public static final double kI = .0;
        public static final double kD = .0;
    }
}
