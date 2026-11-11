package org.firstinspires.ftc.teamcode.Subsystems.nav;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Subsystems.Mecanum;

public class AutoMecanum {
    private final Mecanum _mecanum;
    private final Navigation _nav;

    public AutoMecanum(Mecanum _mecanum, Navigation _nav) {
        this._mecanum = _mecanum;
        this._nav = _nav;
    }

    public static class StrafeError {
        public static final StrafeError NIL = new StrafeError(0, 0);
        public final double strafe, forward;

        public StrafeError(double strafe, double forward) {
            this.strafe = strafe;
            this.forward = forward;
        }
    }
    public static class HeadingError {
        public static final HeadingError NIL = new HeadingError(AngleUnit.RADIANS, 0);
        private final double rotationRadians;

        public HeadingError(AngleUnit unit, double rot) {
            this.rotationRadians = unit.toRadians(rot);
        }

        public double getRotation(AngleUnit unit) {
            return unit.fromRadians(rotationRadians);
        }
    }

    public StrafeError strafeErrorTowards(Position position) {
        double strafeError = _nav.getPosition().x - position.x;
        double forwardError = _nav.getPosition().y - position.y;
        return new StrafeError(strafeError, forwardError);
    }
    public HeadingError headingErrorTowards(AngleUnit unit, double angle) {
        return new HeadingError(unit, _nav.getRotation(unit) - angle);
    }

    public void driveError(StrafeError strafeError, HeadingError headingError) {
        _mecanum.FieldRelative(strafeError.forward, strafeError.strafe, headingError.getRotation(AngleUnit.RADIANS));
    }

    public void driveTowards(Position position) {
        driveError(strafeErrorTowards(position), HeadingError.NIL);
    }
    public void rotateTowards(AngleUnit unit, double rot) {
        driveError(StrafeError.NIL, headingErrorTowards(unit, rot));
    }

    public void driveTowards(Position position, AngleUnit unit, double rot) {
        driveError(strafeErrorTowards(position), headingErrorTowards(unit, rot));
    }
}
