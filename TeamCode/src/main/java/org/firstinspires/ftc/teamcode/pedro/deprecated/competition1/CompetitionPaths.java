package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoDrive;
import org.firstinspires.ftc.teamcode.pedro.deprecated.AutoField;

import java.util.ArrayList;
import java.util.List;

final class CompetitionPaths {
    private final AutoField field;
    private static final double AUDIENCE_PARK_Y = 100;
    private static final long HIVE_CHECK_DELAY_MS = 5000;
    private static final int FLOWER_CYCLES = 3;
    private static final double FLOWER_TRAVEL_IN = 3;
    private final Pose start, garden;

    CompetitionPaths(AutoField field) {
        this.field = field;
        start = field.pose(Constants.RED_AUDIENCE_START_X_IN, Constants.RED_AUDIENCE_START_Y_IN, 180);
        garden = field.pose(8, 6.75, 180);
    }

    Route twoTipAudience() {
        Pose approach = field.pose(39, 123, 90);
        double flowerY = 135;
        Pose flower = field.pose(39, flowerY, 90);
        Pose backedOut = field.pose(39, flowerY - FLOWER_TRAVEL_IN, 90);
        List<Step> steps = new ArrayList<>();
        steps.add(goToGarden(0.35));
        steps.add(crossFromGarden(approach));
        steps.add(new Step("getFlowerShoot", Paths.line(approach, flower).tangent(), 0));
        // Keep facing the flower and never advance beyond the original pickup point.
        for (int i = 1; i <= FLOWER_CYCLES; i++) {
            steps.add(flowerMove("flowerOut" + i, flower, backedOut, 0));
            steps.add(flowerMove("flowerIn" + i, backedOut, flower, i == FLOWER_CYCLES ? 2000 : 0));
        }
        steps.add(scorerPark(flower, field.control(42.08, 106.71), 107));
        return new Route(start, steps.toArray(new Step[0]));
    }

    private Step scorerPark(Pose flower, Pose parkControl, double parkY) {
        Pose park = field.pose(11.762971374153391, parkY, 0);
        return new Step("park", Paths.curve(flower, parkControl, park).linear(flower, park), 0);
    }

    Route oneTipAudience() {
        Pose park = field.pose(6, AUDIENCE_PARK_Y, 90);
        return new Route(start,
                goToGarden(0.25),
                goBackShootCheck(),
                new Step("park", Paths.line(start, park).linear(start, park), 0));
    }

    Route oneTipScoreTable() {
        Pose start = field.pose(29.5, 132, 90);
        Pose approach = field.pose(46.5, 118, 90);
        Pose flower = field.pose(46.5, 125, 90);
        Pose park = field.pose(17, 125, 0);
        Pose parkControl = field.control(48.52, 103.12);
        return new Route(start,
                new Step("approachFlower", Paths.line(start, approach).linear(start, approach), 0),
                new Step("getFlower", Paths.line(approach, flower).tangent(), 500),
                new Step("park", Paths.curve(flower, parkControl, park).linear(flower, park), 0));
    }

    private Step goToGarden(double maxSpeed) {
        Path approach = Paths.line(start, garden)
                .linear(start, garden)
                .with(Constants.foresightConfig.maxPathSpeed.at(maxSpeed));
        return new Step("goToGarden", approach, 500, 2.5);
    }

    private Step goBackShootCheck() {
        return new Step("goBackShootCheck", Paths.line(garden, start).reverseTangent(), HIVE_CHECK_DELAY_MS);
    }

    private Step crossFromGarden(Pose approach) {
        // Pull away from the garden wall as the chassis rotates. No stop at start.
        return new Step("crossFromGarden", Paths.curve(garden, start,
                field.control(8, 105), approach).linear(garden, approach), 0);
    }

    private Step flowerMove(String name, Pose from, Pose to, long waitMs) {
        return new Step(name, Paths.line(from, to).constant(from)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.35)), waitMs);
    }

    static final class Route {
        final Pose start;
        final Step[] steps;

        Route(Pose start, Step... steps) {
            this.start = start;
            this.steps = steps;
        }
    }

    static final class Step {
        final String name;
        final Path path;
        final long waitAfterMs;
        private final double timeoutToleranceIn;

        Step(String name, Path path, long waitAfterMs) {
            this(name, path, waitAfterMs, 0);
        }

        Step(String name, Path path, long waitAfterMs, double timeoutToleranceIn) {
            this.name = name;
            this.path = path;
            this.waitAfterMs = waitAfterMs;
            this.timeoutToleranceIn = timeoutToleranceIn;
        }

        boolean finishTimeout(Follower follower, long timeoutMs) {
            Pose pose = follower.pose();
            Pose end = path.endPose();
            double error = Math.hypot(end.x() - pose.x(), end.y() - pose.y());
            double headingError = Math.IEEEremainder(end.heading() - pose.heading(), 2 * Math.PI);
            if (timeoutToleranceIn > 0 && error <= timeoutToleranceIn
                    && Math.abs(headingError) <= Math.toRadians(10)) {
                follower.stop();
                follower.drivetrain.stop(true);
                RobotLog.ii("AutoDrive", "%s within %.2f in at timeout, continuing pickup", name, error);
                return true;
            }
            AutoDrive.stopTimedOutPath(follower, path, timeoutMs);
            return false;
        }
    }
}
