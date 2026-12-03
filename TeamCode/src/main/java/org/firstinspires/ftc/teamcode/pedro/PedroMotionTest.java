package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/** Shared Hold, Line, and Curve behavior for AutoTune and Driver Station tests. */
public final class PedroMotionTest {
    public enum Mode { HOLD, LINE, CURVE }

    private final Follower follower;
    private final Mode mode;
    private final Path outbound;
    private final Path inbound;
    private boolean forward = true;

    public PedroMotionTest(Follower follower, Mode mode, double distance) {
        if (mode != Mode.HOLD && (!Double.isFinite(distance) || distance <= 0)) {
            throw new IllegalArgumentException("Test distance must be positive and finite");
        }
        this.follower = follower;
        this.mode = mode;
        if (mode == Mode.LINE) {
            outbound = line(Pose.zero(), new Pose(distance, 0, 0)).constant(0);
            inbound = line(new Pose(distance, 0, 0), Pose.zero()).constant(0);
        } else if (mode == Mode.CURVE) {
            outbound = curve(Pose.zero(), new Pose(distance, 0), new Pose(distance, distance)).tangent();
            inbound = curve(new Pose(distance, distance), new Pose(distance, 0), Pose.zero()).tangent();
        } else {
            outbound = null;
            inbound = null;
        }
    }

    public void start() {
        follower.setPose(Pose.zero());
        follower.update();
        forward = true;
        if (mode == Mode.HOLD) follower.hold(Pose.zero());
        else follower.follow(outbound);
    }

    public void update() {
        follower.update();
        if (mode != Mode.HOLD && follower.atParametricEnd()) {
            follower.follow(forward ? inbound : outbound);
            forward = !forward;
        }
    }
}
