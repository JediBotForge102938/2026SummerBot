package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroMotionTest;
import org.firstinspires.ftc.teamcode.subsystems.RobotProfile;

abstract class PedroMotionTestOpMode extends OpMode {
    private final PedroMotionTest.Mode mode;
    private RobotProfile profile;
    private Follower follower;
    private PedroMotionTest test;
    private double distance = 48;
    private boolean left;
    private boolean right;

    PedroMotionTestOpMode(PedroMotionTest.Mode mode) {
        this.mode = mode;
    }

    @Override public void init() {
        profile = RobotProfile.loadActive(null);
        follower = new Follower(PedroConstants.localizer(hardwareMap),
                PedroConstants.drivetrain(hardwareMap),
                new Foresight(PedroConstants.foresightConfig(profile)));
        follower.setPose(Pose.zero());
        left = gamepad1.dpad_left;
        right = gamepad1.dpad_right;
        publish(false);
    }

    @Override public void init_loop() {
        boolean decrease = gamepad1.dpad_left && !left && !gamepad1.dpad_right;
        boolean increase = gamepad1.dpad_right && !right && !gamepad1.dpad_left;
        if (mode != PedroMotionTest.Mode.HOLD) {
            if (decrease) distance = Math.max(6, distance - 6);
            if (increase) distance = Math.min(144, distance + 6);
        }
        left = gamepad1.dpad_left;
        right = gamepad1.dpad_right;
        publish(false);
    }

    @Override public void start() {
        test = new PedroMotionTest(follower, mode, distance);
        test.start();
    }

    @Override public void loop() {
        test.update();
        publish(true);
    }

    @Override public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    private void publish(boolean running) {
        telemetry.addData("Robot profile", profile.name);
        telemetry.addData("Pedro test", mode);
        if (mode != PedroMotionTest.Mode.HOLD) {
            telemetry.addData("Distance (in)", "%.0f", distance);
            if (!running) telemetry.addLine("D-pad left/right adjusts distance by 6 in");
        }
        telemetry.addLine(running ? "Press STOP to end" : "Clear the area; START begins motion");
        if (running) {
            Pose pose = follower.pose();
            Velocity velocity = follower.velocity();
            telemetry.addData("Pose (in, deg)", "X %.2f Y %.2f H %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Velocity (in/s, deg/s)", "X %.2f Y %.2f H %.1f",
                    velocity.vx, velocity.vy, Math.toDegrees(velocity.omega));
        }
    }
}
