package org.firstinspires.ftc.teamcode.Subsystems.nav;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.List;

public class Navigation {

    private static final double CAMERA_PERIOD_SECONDS = 1.0;
    private static final double MAX_CAM_HEADING_ERR = Math.toRadians(35);
    private static final double SNAP_ERR = Math.toRadians(15);
    private static final double TRACK_GAIN = 0.2;
    private static final int HISTORY_LIMIT = 120;

    private static final class PoseSample {
        final long nanos;
        double x;
        double y;

        PoseSample(long nanos, double x, double y) {
            this.nanos = nanos;
            this.x = x;
            this.y = y;
        }
    }

    private final List<PoseSample> _history = new ArrayList<>(HISTORY_LIMIT);
    private final Vision _vision;
    private final IMU _imu;
    private final ElapsedTime _cameraTimer = new ElapsedTime();

    private double _x;
    private double _y;
    private boolean _haveFix;
    private long _fixNanos = -1;
    private boolean _tracking;
    private double _imuRadianOffset;
    private double _lastCamHeadingError;
    private int _lastDetectionCount;

    public double getImuHeading(AngleUnit unit) {
        return unit.fromRadians(_imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }

    public double getRotation(AngleUnit unit) {
        return unit.fromRadians(AngleUnit.normalizeRadians(
                _imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) + _imuRadianOffset));
    }

    public void setImuHeading(AngleUnit unit, double rot) {
        _imuRadianOffset = AngleUnit.normalizeRadians(
                unit.toRadians(rot) - _imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }

    public void resetImu() {
        _imu.resetYaw();
        _imuRadianOffset = 0;
        _tracking = false;
    }

    public Navigation(Vision vision, IMU imu) {
        _vision = vision;
        _imu = imu;

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    }

    public void submitFieldFix(double xIn, double yIn, double headingRadians) {
        applyHeadingFix(headingRadians, true);
        applyPositionFix(xIn, yIn, -1);
        _tracking = true;
        _haveFix = true;
    }

    public void submitOdometry(double forwardIn, double strafeIn) {
        double heading = getRotation(AngleUnit.RADIANS);
        _x += strafeIn * Math.cos(heading) - forwardIn * Math.sin(heading);
        _y += forwardIn * Math.cos(heading) + strafeIn * Math.sin(heading);

        _history.add(new PoseSample(System.nanoTime(), _x, _y));
        if (_history.size() > HISTORY_LIMIT) _history.remove(0);
    }

    public void tick() {
        if (_cameraTimer.seconds() < CAMERA_PERIOD_SECONDS) return;
        _cameraTimer.reset();

        List<AprilTagDetection> detections = _vision.sampleAprilTags();
        _lastDetectionCount = detections.size();

        boolean acquiring = !_haveFix || !_tracking;

        double sinAcc = 0, cosAcc = 0, sumX = 0, sumY = 0;
        int usable = 0;
        long fixNanos = -1;

        for (AprilTagDetection detection : detections) {
            if (detection.robotPose == null) continue;

            // heading is in roll for some reason
            double camHeading = detection.robotPose.getOrientation().getRoll(AngleUnit.RADIANS);

            double err = AngleUnit.normalizeRadians(camHeading - getRotation(AngleUnit.RADIANS));
            if (!acquiring && Math.abs(err) > MAX_CAM_HEADING_ERR) continue;

            sinAcc += Math.sin(camHeading);
            cosAcc += Math.cos(camHeading);

            Position position = detection.robotPose.getPosition().toUnit(DistanceUnit.INCH);
            sumX += position.x;
            sumY += position.y;

            if (detection.frameAcquisitionNanoTime > 0) {
                fixNanos = Math.max(fixNanos, detection.frameAcquisitionNanoTime);
            }
            usable++;
        }

        if (usable == 0) {
            _tracking = false;
            return;
        }

        applyHeadingFix(Math.atan2(sinAcc, cosAcc), acquiring);
        applyPositionFix(sumX / usable, sumY / usable, fixNanos);
        _tracking = true;
        _haveFix = true;
    }

    private void applyHeadingFix(double camHeading, boolean acquiring) {
        double err = AngleUnit.normalizeRadians(camHeading - getRotation(AngleUnit.RADIANS));
        _lastCamHeadingError = err;

        double gain = (acquiring || Math.abs(err) > SNAP_ERR) ? 1.0 : TRACK_GAIN;
        _imuRadianOffset = AngleUnit.normalizeRadians(_imuRadianOffset + gain * err);
    }

    private void applyPositionFix(double xIn, double yIn, long fixNanos) {
        int anchor = -1;
        if (fixNanos > 0) {
            for (int i = _history.size() - 1; i >= 0; i--) {
                if (_history.get(i).nanos <= fixNanos) {
                    anchor = i;
                    break;
                }
            }
        }

        if (anchor >= 0) {
            double dx = xIn - _history.get(anchor).x;
            double dy = yIn - _history.get(anchor).y;
            for (int i = anchor; i < _history.size(); i++) {
                _history.get(i).x += dx;
                _history.get(i).y += dy;
            }
            PoseSample newest = _history.get(_history.size() - 1);
            _x = newest.x;
            _y = newest.y;
        } else {
            _x = xIn;
            _y = yIn;
        }

        _fixNanos = fixNanos > 0 ? fixNanos : System.nanoTime();
    }

    public Position getPosition() {
        return new Position(DistanceUnit.INCH, _x, _y, 0, 0);
    }

    public boolean hasFix() {
        return _haveFix;
    }

    public double fixAgeSeconds() {
        return _haveFix ? (System.nanoTime() - _fixNanos) / 1e9 : Double.POSITIVE_INFINITY;
    }

    public void submitTelemetry(Telemetry telemetry) {
        Position position = getPosition();
        telemetry.addData("[nav] position x", position.x);
        telemetry.addData("[nav] position y", position.y);
        telemetry.addData("[nav] heading", getRotation(AngleUnit.DEGREES));
        telemetry.addData("[nav] imu heading", getImuHeading(AngleUnit.DEGREES));
        telemetry.addData("[nav] has fix", hasFix());
        telemetry.addData("[nav] fix age s", fixAgeSeconds());
        telemetry.addData("[nav] tags seen", _lastDetectionCount);
        telemetry.addData("[nav] cam err deg", Math.toDegrees(_lastCamHeadingError));
    }
}
