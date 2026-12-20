package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@Autonomous(name = "Red 3 tip Nectar", group = "Test", preselectTeleOp = "23382 Teleop")
public final class Red3TipNectar extends OpMode {
    private static final Pose HOME = new Pose(31.5, 6.5, Math.PI);
    // In AutoPaths.audience3Tip() order. Add mechanism actions at leg entry or arrival.
    private enum Leg {
        GARDEN, TOP_APPROACH, TOP_LOAD, CENTER_APPROACH, CENTER, CENTER_RETURN,
        LEFT_APPROACH, LEFT_LOAD, FINAL_RETURN, PARK
    }

    private final Path[] paths = AutoPaths.RED.audience3Tip(HOME);
    private final turret gun = new turret();
    private Follower drive;
    private GoBildaPinpointDriver pinpoint;
    private Leg leg;
    private double deadline;
    private boolean done;

    @Override public void init() {
        Constants.selectedTeam = Constants.colorRight;
        drive = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        drive.setPose(HOME);
        gun.initTracking(hardwareMap);
        paths[0] = paths[0].with(Constants.foresightConfig.maxPathSpeed.at(0.40),
                Constants.foresightConfig.maxAccelerationConstraint.at(85.0));
        paths[1] = paths[1].with(Constants.foresightConfig.maxAccelerationConstraint.at(85.0));
    }

    @Override public void init_loop() {
        drive.localizer.update();
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Start", HOME);
        track(HOME);
    }

    private void track(Pose pose) {
        boolean audience = gun.selectAudience(pose, telemetry,
                leg != Leg.TOP_APPROACH && leg != Leg.TOP_LOAD, Constants.colorRight, System.nanoTime());
        Pose cell = Constants.hiveCellTarget(audience, false);
        double shift = ShotTable.trialAimShift(pose.x(), pose.y(), cell.x());
        gun.aimAtFieldPoint(pose, new Pose(cell.x() + shift, cell.y()), 0, 0, telemetry);
    }

    @Override public void start() {
        Constants.setTeleOpAutoAlliance(Constants.colorRight);
        resetRuntime();
        begin(Leg.GARDEN);
    }

    private void begin(Leg next) {
        leg = next;
        Path path = paths[leg.ordinal()];
        deadline = getRuntime() + 2 + path.curve.length() * .035;
        drive.follow(path);
    }

    @Override public void loop() {
        if (done) return;
        drive.update();
        Pose pose = drive.pose();
        telemetry.addData("Path", leg);
        telemetry.addData("Pose", pose);
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY
                || !Double.isFinite(pose.x() + pose.y() + pose.heading())) {
            finish("Localization unavailable");
            return;
        }
        if (getRuntime() >= Math.min(29.5, deadline)) {
            finish("Timeout");
            return;
        }
        track(pose);
        if (!drive.isBusy()) arrive(pose);
    }

    private void arrive(Pose pose) {
        Pose goal = paths[leg.ordinal()].endPose();
        if (Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()) > 1.25
                || Math.abs(Math.IEEEremainder(pose.heading() - goal.heading(), 2 * Math.PI))
                > Math.toRadians(4)) {
            finish("Missed endpoint");
        } else if (leg == Leg.PARK) {
            finish("Parked");
        } else {
            begin(Leg.values()[leg.ordinal() + 1]);
        }
    }

    private void finish(String reason) {
        if (done) return;
        done = true;
        if (drive != null) {
            drive.stop();
            drive.drivetrain.stop(true);
        }
        gun.stopTracking();
        telemetry.addData("Stopped", reason);
    }

    @Override public void stop() {
        finish("SDK stop");
    }
}
