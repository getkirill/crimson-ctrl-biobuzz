package org.firstinspires.ftc.teamcode.Subsystems.nav;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * Queues paths.
 */
public class Pathfinder {


    public static class Target {
        private final Position _position;
        private final double _headingRadians;

        public Target(Position _position, AngleUnit unit, double heading) {
            this._position = _position;
            this._headingRadians = unit.toRadians(heading);
        }

        public Position getPosition() {
            return _position;
        }

        public double getHeading(AngleUnit unit) {
            return unit.fromRadians(_headingRadians);
        }
    }
    private final Navigation _nav;
    private final AutoMecanum _autoMecanum;
    private final List<Target> _routeQueue = new ArrayList<>();

    public Pathfinder(Navigation _nav, AutoMecanum _autoMecanum) {
        this._nav = _nav;
        this._autoMecanum = _autoMecanum;
    }

    public void enqueueTarget(Target target) {
        _routeQueue.add(target);
    }

    public Optional<Target> getTarget() {
        if(_routeQueue.isEmpty()) return Optional.empty();
        Target tgt =  _routeQueue.get(0);
        Position cur = _nav.getPosition();
        if(tgt._position.x - cur.x < 0.01 && tgt._position.y - cur.y < 0.01) {
            _routeQueue.remove(0);
        }
        return _routeQueue.isEmpty() ? Optional.empty() : Optional.of(_routeQueue.get(0));
    }

    public void tick() {
        Optional<Target> targetOpt = getTarget();
        if(!targetOpt.isPresent()) return;
        Target target = targetOpt.get();
        _autoMecanum.driveTowards(target.getPosition(), AngleUnit.RADIANS, target.getHeading(AngleUnit.RADIANS));
    }

    public void submitTelemetry(Telemetry telemetry) {
        Optional<Target> targetOpt = getTarget();
        if(!targetOpt.isPresent()) {
            telemetry.addLine("[pathfinder] no enqueued targets");
            return;
        }
        Target target = targetOpt.get();
        AutoMecanum.StrafeError strafeError = _autoMecanum.strafeErrorTowards(target.getPosition());
        telemetry.addData("[pathfinder] enqueued #", _routeQueue.size());
        telemetry.addData("[pathfinder] pos err forward", strafeError.forward);
        telemetry.addData("[pathfinder] pos err strafe", strafeError.strafe);
        telemetry.addData("[pathfinder] heading err", _autoMecanum.headingErrorTowards(AngleUnit.DEGREES, target.getHeading(AngleUnit.DEGREES)).getRotation(AngleUnit.DEGREES));
    }
}
