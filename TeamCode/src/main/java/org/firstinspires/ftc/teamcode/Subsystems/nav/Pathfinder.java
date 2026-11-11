package org.firstinspires.ftc.teamcode.Subsystems.nav;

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
        Optional<Target> tgt = getTarget();
        if(!tgt.isPresent()) return;
        _autoMecanum.driveTowards(tgt.get().getPosition(), AngleUnit.RADIANS, tgt.get().getHeading(AngleUnit.RADIANS));
    }
}
