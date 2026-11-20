package org.firstinspires.ftc.teamcode.Subsystems.nav;

import androidx.annotation.Nullable;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;

public class Navigation {
//    private final IMU _imu;

    public static class Measurement {
        private final MeasurementSource source;
        @Nullable
        private Position position;
        private Double radiansRotation = Double.NaN;


        public Measurement(MeasurementSource source, @Nullable Position position, AngleUnit unit, double rotation) {
            this.source = source;
            this.position = position;
            this.radiansRotation = unit.toRadians(rotation);
        }
        public Measurement(MeasurementSource source, @Nullable Position position) {
            this.source = source;
            this.position = position;
        }


        public Measurement(MeasurementSource source, AngleUnit unit, double rotation) {
            this.source = source;
            this.radiansRotation = unit.toRadians(rotation);
        }

        @Nullable
        public Position getPosition() {
            return position;
        }

        public Optional<Double> getRotation(AngleUnit unit) {
            return Double.isNaN(radiansRotation) ? Optional.empty() : Optional.of(radiansRotation);
        }
    }

    final int MAX_MEASUREMENTS = 10;
    private final List<Measurement> _measurements = new ArrayList<>(MAX_MEASUREMENTS);
    private Position _cachedPosition = null;
    private double _cachedRadianRotation = Double.NaN;
    private final Vision _vision;
    private final IMU _imu;
    private double _imuRadianOffset;

    /**
     * Returns IMU heading with offset computed from camera measurements.
     * @param unit Unit
     * @return heading in unit
     */
    public double getImuHeading(AngleUnit unit) {
        return _imu.getRobotYawPitchRollAngles().getYaw(unit) + unit.fromRadians(_imuRadianOffset);
    }

    /**
     * Calibrate IMU offset.
     * @param unit Unit
     * @param rot heading in unit
     */
    public void setImuHeading(AngleUnit unit, double rot) {
        _imuRadianOffset = unit.toRadians(rot) - _imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void resetImu() {
        _imu.resetYaw();
        _imuRadianOffset = 0;
    }

    public Navigation(Vision vision, IMU imu) {
        _vision = vision;
        _imu = imu;

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
        )));
    }

    public enum MeasurementSource {
        CAMERA, IMU
    }

    public void submitMeasurement(Measurement measurement) {
        if (_measurements.size() == MAX_MEASUREMENTS) {
            _measurements.remove(MAX_MEASUREMENTS - 1);
        }
        _cachedPosition = null;
        _cachedRadianRotation = Double.NaN;
        _measurements.add(0, measurement);
    }

    public Position getPosition() {
        if (_cachedPosition != null) return _cachedPosition;
        Position average = new Position();
        int measurements = 0;
        for (Measurement measurement : _measurements) {
            if(measurement.position == null) continue;
            Position convertedPosition = measurement.position.toUnit(average.unit);
            average.x += convertedPosition.x;
            average.y += convertedPosition.y;
            average.z += convertedPosition.z;
            measurements++;
            if (measurement.source == MeasurementSource.CAMERA) break;
        }
        average.x /= measurements;
        average.y /= measurements;
        average.z /= measurements;
        average.acquisitionTime = _measurements.stream().filter(it -> it.position != null).max(Comparator.comparingLong(it -> it.position.acquisitionTime)).map(it -> {
            assert it.position != null;
            return it.position.acquisitionTime;
        }).orElse(0L);
        _cachedPosition = average;
        return _cachedPosition;
    }

    public double getRotation(AngleUnit unit) {
        if (!Double.isNaN(_cachedRadianRotation)) return unit.fromRadians(_cachedRadianRotation);
        double radianAverage = 0;
        int measurements = 0;
        final int CONSIDER_ONLY_N_MEASUREMENTS_FOR_ROTATION = 2;
        for (int i = 0; i < Math.min(CONSIDER_ONLY_N_MEASUREMENTS_FOR_ROTATION, _measurements.size()); i++) {
            Measurement measurement = _measurements.get(i);
            Optional<Double> rotation = measurement.getRotation(AngleUnit.RADIANS);
            if(!rotation.isPresent()) continue;
            radianAverage += rotation.get();
            measurements++;
            if (measurement.source == MeasurementSource.CAMERA) {
                setImuHeading(AngleUnit.RADIANS, rotation.get());
                break;
            }
        }
        radianAverage /= measurements;
        _cachedRadianRotation = radianAverage;
        return unit.fromRadians(_cachedRadianRotation);
    }
    ElapsedTime _timer = new ElapsedTime();
    public void tick() {
        if(_timer.seconds() < 1) return;
        _timer.reset();
        submitMeasurement(new Measurement(MeasurementSource.IMU, AngleUnit.RADIANS, getImuHeading(AngleUnit.RADIANS)));
        List<AprilTagDetection> aprilTags = _vision.sampleAprilTags();
        for(AprilTagDetection detection : aprilTags) {
            submitMeasurement(new Measurement(
                    MeasurementSource.CAMERA,
                    detection.robotPose.getPosition(),
                    AngleUnit.RADIANS,
                    detection.robotPose.getOrientation().getRoll(AngleUnit.RADIANS)
            ));
        }
    }

    public void submitTelemetry(Telemetry telemetry) {
        telemetry.addData("[nav] position x", getPosition().x);
        telemetry.addData("[nav] position y", getPosition().y);
        telemetry.addData("[nav] position z", getPosition().z);
        telemetry.addData("[nav] heading o", getRotation(AngleUnit.DEGREES));
    }
}
