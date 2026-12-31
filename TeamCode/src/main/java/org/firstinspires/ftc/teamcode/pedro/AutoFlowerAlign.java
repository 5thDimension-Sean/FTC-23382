package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.pedro.subsystem.FlowerCamera;

/** A short, optional camera correction while Pedro holds the staging point. */
final class AutoFlowerAlign {
    private final FlowerCamera camera = new FlowerCamera();
    private final FlowerApproach approach = new FlowerApproach();
    private boolean enabled, active;

    void enableIfAvailable(OpMode op) {
        if (!camera.available()) camera.init(op.hardwareMap);
        enabled = camera.available();
        camera.idle();
    }

    void preview(OpMode op) {
        if (op.gamepad1.yWasPressed()) {
            enabled = !enabled;
            if (enabled && !camera.available()) camera.init(op.hardwareMap);
            camera.idle();
        }
        if (enabled) camera.poll();
        op.telemetry.addData("Flower G1 Y / Triangle", enabled ? camera.status() : "Off");
    }

    void beginApproach() {
        camera.idle();
        approach.reset();
        active = false;
    }

    // Right is +X at the red top flower and +Y at the red left flower.
    private static Pose shift(Pose pose, double right) {
        return new Pose(pose.x() + right * Math.sin(pose.heading()),
                pose.y() - right * Math.cos(pose.heading()), pose.heading());
    }

    boolean needsStop() { return enabled && camera.available(); }

    Pose stagingTarget(Pose planned) {
        return shift(planned, approach.offset());
    }

    boolean waiting(OpMode op, Follower drive, Pose staging, Pose pose, boolean settled, long now) {
        if (!needsStop()) return false;
        if (!active && !settled) return false;
        active = true;
        if (settled) camera.poll();
        else camera.idle();
        int x = camera.confirmedCenter();
        double right = (pose.x()-staging.x()) * Math.sin(staging.heading())
                - (pose.y()-staging.y()) * Math.cos(staging.heading());
        FlowerApproach.Action action = approach.update(now, settled, right, x);
        op.telemetry.addData("Flower", "%s / %s / %.2f in", camera.status(), action, right);
        if (action == FlowerApproach.Action.WAIT) return true;
        camera.idle();
        RobotLog.ii("FlowerAlign", "%s x=%d right=%.2f target=%.2f", action, x, right, approach.offset());
        if (action == FlowerApproach.Action.NUDGE || action == FlowerApproach.Action.RESTORE) {
            drive.hold(shift(staging, approach.offset()));
            return true;
        }
        return false;
    }

    Path pickup(Path planned, Pose pose) {
        double offset = approach.offset();
        if (offset == 0) return planned;
        Pose end = shift(planned.endPose(), offset);
        return Paths.line(pose, end).constant(end.heading());
    }

    void stop() { camera.stop(); }
}
