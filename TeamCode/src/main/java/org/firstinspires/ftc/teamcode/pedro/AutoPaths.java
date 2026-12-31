package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/** Geometry only. Source projects and wait metadata live in doc/paths/competition.
 * Use path[0].get(0) for the actual start heading. Audience project metadata
 * says 90 degrees even though all three first legs explicitly hold 180.
 */
public enum AutoPaths {
    RED, BLUE;

    private Pose point(double x, double y) {
        double edge = 2 * Constants.FIELD_CENTER_IN;
        return this == BLUE ? new Pose(edge - x, edge - y) : new Pose(x, y);
    }

    private double angle(double degrees) {
        return Math.toRadians(degrees + (this == BLUE ? 180 : 0));
    }

    private Interpolator turn(double start, double end) {
        return Interpolator.linear(angle(start), angle(end));
    }

    private Interpolator corridor() {
        return Interpolator.piecewise()
                .until(0.25078017503243644, turn(180, 100))
                .until(0.8022892565203693, turn(100, 70))
                .until(1, turn(70, 90));
    }

    // Preserve the exported waypoints and headings. Ease the first/last 15%
    // of each heading interval so yaw rate meets continuously at the knots.
    private Interpolator easedTurn(double start, double end) {
        return (curve, u) -> {
            double ramp = .15;
            double edge = Math.min(u, 1 - u);
            double progress = edge < ramp ? edge * edge / (2 * ramp) : edge - ramp / 2;
            progress /= 1 - ramp;
            return angle(start + (end - start) * (u > .5 ? 1 - progress : progress));
        };
    }

    private Interpolator parkTurn() {
        return Interpolator.piecewise()
                .until(0.12174817511398602, turn(180, 180))
                .until(0.40270550230010754, turn(180, 90))
                .until(1, turn(90, 90));
    }

    public Path[] audience3Tip() {
        return audience3Tip(point(33, 7), 11, 46.5, 127);
    }

    Path[] nectar2Tip(Pose home, boolean rapid) {
        // Blend the return into the crossing. Keep the tested pickup and loader offsets.
        // The last runs were short on the garden stack. Advance 0.25 in farther
        // along the robot's forward direction at the intake endpoint.
        Pose pickup = point(7.75, 7), shot = point(37, 120.25), square = point(44, 121);
        Pose left = point(21, 47);
        return new Path[] {
            Paths.line(home, pickup).constant(angle(180)),
            Paths.curve(pickup, point(31, 7), point(23, 97), shot)
                    .heading(easedTurn(180, 90)),
            Paths.line(shot, square).constant(angle(90))
                    .with(Constants.foresightConfig.maxPathSpeed.at(.45)),
            Paths.line(square, point(44, 128)).constant(angle(90)),
            // Use the former deeper retry endpoint on the single left pass.
            Paths.line(left, point(rapid ? 11.25 : 14.5, 47)).constant(angle(180))
        };
    }

    Pose nectar25Home() {
        return point(33.2081, 7.75).withHeading(angle(180));
    }

    private Pose nectar25LeftStaging() { return point(23.4849, 47); }
    private Pose nectar25ParkPose() { return point(11.7186, 88.5633); }

    Path[] nectar25(Pose home) {
        Pose pickup = point(14.8, 7.75), shot = point(31.8708, 132.5);
        Pose top = point(45.4, 118.3065);
        return new Path[] {
            Paths.line(home, pickup).constant(angle(180)),
            // Gain wall clearance before yawing and keep the chassis west of the Hive.
            Paths.curve(pickup, point(28, 32), point(35, 96), shot)
                    .heading(Interpolator.piecewise().until(.18, turn(180, 180))
                            .until(.88, easedTurn(180, 270)).until(1, turn(270, 270))),
            // Pull away from the top wall before turning through 180 degrees.
            Paths.curve(shot, point(31.8708, 107), point(45.4, 103), top)
                    .heading(Interpolator.piecewise().until(.23, turn(270, 270))
                            .until(.84, easedTurn(270, 450)).until(1, turn(90, 90)))
                    .with(Constants.foresightConfig.maxPathSpeed.at(.55)),
            Paths.line(top, point(45.4, 126.7)).constant(angle(90)),
            Paths.line(nectar25LeftStaging(), point(14.8, 47)).constant(angle(180))
        };
    }

    Path nectar25LeftApproach(Pose clear) {
        return Paths.curve(clear, point(28, 99), point(26.5296, 72.5791), nectar25LeftStaging())
                .heading(easedTurn(90, 180))
                .with(Constants.foresightConfig.maxPathSpeed.at(.90));
    }

    Path nectar25AudienceShot(Pose clear) {
        return Paths.line(clear, point(41.897, 9))
                .heading(Interpolator.piecewise().until(.82, easedTurn(180, 90)).until(1, turn(90, 90)))
                .with(Constants.foresightConfig.maxPathSpeed.at(.90));
    }

    Path nectar25Park(Pose from, boolean fromAudienceShot) {
        if (fromAudienceShot) return Paths.line(from, nectar25ParkPose()).constant(angle(90));
        if (from.y() > 124) {
            return Paths.curve(from, point(31, 110), nectar25ParkPose())
                    .heading(Interpolator.piecewise()
                            .until(.35, Interpolator.constant(from.heading()))
                            .until(1, easedTurn(270, 90)));
        }
        return Paths.curve(from, point(27, 94), nectar25ParkPose())
                .heading(Interpolator.linear(from.heading(), angle(90)));
    }

    private static final double HIVE_DOWN_X = 58.363319396972656;
    private static final double HIVE_DOWN_START_Y = 133.40582275390625;

    // Both volleys use the same near-wall pose. Leave the long drive for after preload.
    private Pose hiveDownShot() {
        return point(HIVE_DOWN_X, HIVE_DOWN_START_Y - 1.5);
    }

    /** Red score-table 1TIP. Build the return and park from measured departure poses. */
    Path[] hiveDown1Tip() {
        Pose home = point(HIVE_DOWN_X, HIVE_DOWN_START_Y);
        Pose preload = hiveDownShot();
        Pose distance = point(HIVE_DOWN_X, 115);
        Pose staging = point(44, 115);
        return new Path[] {
            Paths.line(home, preload).constant(angle(270))
                    .with(Constants.foresightConfig.maxPathSpeed.at(.20)),
            Paths.line(preload, distance).heading(turn(270, 180))
                    .with(Constants.foresightConfig.maxPathSpeed.at(.35)),
            Paths.line(distance, staging).heading(turn(180, 90))
                    .with(Constants.foresightConfig.maxPathSpeed.at(.35)),
            // Leave an inch at the wall with the 13.755-inch forward envelope.
            Paths.line(staging, point(44, 126.7)).constant(angle(90))
        };
    }

    Path hiveDownReturn(Pose clear) {
        return Paths.curve(clear, point(HIVE_DOWN_X, 111), hiveDownShot())
                .heading(turn(90, 270)).with(Constants.foresightConfig.maxPathSpeed.at(.35));
    }

    Path hiveDownPark(Pose shot) {
        // Pull away from the top wall before the rear corner passes the flower.
        return Paths.curve(shot, point(HIVE_DOWN_X, 118), point(GardenTestSequence.PARK_X, GardenTestSequence.PARK_Y))
                .constant(angle(270))
                .with(Constants.foresightConfig.maxPathSpeed.at(.65));
    }

    // Start at the measured clearance point after backing straight off each flower.
    Path nectarLeftApproach(Pose clear) {
        return Paths.curve(clear, point(11, 108), point(32, 57), point(21, 47))
                .heading(easedTurn(90, 180));
    }

    // Keep the narrow side toward the partner through the loading-zone corridor.
    Path nectarWideLeftApproach(Pose clear) {
        return Paths.curve(clear, point(29, 118), point(30, 100), point(30, 70), point(30, 47), point(21, 47))
                .heading(Interpolator.piecewise().until(.56, turn(90, 90)).until(1, easedTurn(90, 180)));
    }

    // From either top shooting position, stay above the partner as we strafe.
    // At 90 degrees the long rear overhang faces the occupied half.
    Path nectarDirectPark(Pose clear) {
        return Paths.curve(clear, point(34, 126), point(25, 126), point(GardenTestSequence.PARK_X, 125))
                .constant(angle(90));
    }

    Path nectarParkShot(Pose clear) {
        // Complete the turn before passing the near half (partner X <= 18, Y <= 107).
        return Paths.curve(clear, point(29, 47), point(29, 62), point(31, 90), point(33, 123),
                        point(32, 123), point(29, 122), point(GardenTestSequence.PARK_X, GardenTestSequence.PARK_Y))
                .heading(Interpolator.piecewise().until(.44, easedTurn(180, 270)).until(1, turn(270, 270)));
    }

    Path nectarLeftShot(Pose clear) {
        return Paths.curve(clear, point(34, 47), point(20, 96), point(37, 120))
                .heading(easedTurn(180, 270));
    }

    private Path[] audience3Tip(Pose home, double gardenX, double flowerX, double flowerY) {
        return new Path[] {
            // Collect Garden Pollen
            Paths.line(home, point(gardenX, 7))
                    .constant(angle(180)),
            // Shoot / TIP 1 Approach
            Paths.curve(point(gardenX, 7), point(26.86, 109.34), point(flowerX, 122))
                    .heading(Interpolator.piecewise()
                            .until(0.25078017503243644, easedTurn(180, 100))
                            .until(0.8022892565203693, easedTurn(100, 70))
                            .until(1, easedTurn(70, 90))),
            // Shoot / TIP 1 Intake
            Paths.line(point(flowerX, 122), point(flowerX, flowerY))
                    .tangent(),
            // Approach Center Garden
            Paths.curve(point(flowerX, flowerY), point(flowerX, 105), point(31.22729692907141, 113.55167785234899), point(25, 72))
                    .heading(turn(90, 180)),
            // Collect Center Garden
            Paths.line(point(25, 72), point(11, 72))
                    .tangent(),
            // Return / Shoot Garden 2
            Paths.curve(point(11, 72), point(31.22729692907141, 50.29216615817691), home)
                    .heading(turn(180, 180)),
            // Approach Left TIP
            Paths.line(home, point(23.883221476510066, 47))
                    .heading(turn(180, 180)),
            // Matchload Left TIP
            Paths.line(point(23.883221476510066, 47), point(14.5, 47))
                    .tangent(),
            // Return / Shoot Left TIP
            Paths.curve(point(14.5, 47), point(33.80805369127517, 48.65446654454173), home)
                    .constant(angle(180)),
            // Park Zone
            Paths.line(home, point(12.13959731543624, 88.60403264192928))
                    .heading(parkTurn()),
        };
    }

    public Path[] audience2Tip() {
        return new Path[] {
            // Collect Garden Pollen
            Paths.line(point(33, 7), point(11, 7))
                    .constant(angle(180)),
            // Return / Shot Check?
            Paths.line(point(11, 7), point(33, 7))
                    .reverseTangent(),
            // Shoot / TIP 1 Approach
            Paths.curve(point(33, 7), point(26.86, 109.34), point(46.5, 122))
                    .heading(corridor()),
            // Shoot / TIP 1 Intake
            Paths.line(point(46.5, 122), point(46.5, 127))
                    .tangent(),
            // Approach Left TIP
            Paths.curve(point(46.5, 127), point(46.5, 105), point(19.5, 105), point(19.5, 47))
                    .heading(turn(90, 180)),
            // Collect Left TIP
            Paths.line(point(19.5, 47), point(14.5, 47))
                    .tangent(),
            // Return to Start Lane
            Paths.curve(point(14.5, 47), point(33, 47), point(33, 7))
                    .reverseTangent(),
            // Move to Left Zone
            Paths.line(point(33, 7), point(11, 89))
                    .heading(turn(90, 90)),
        };
    }

    public Path[] audience1Tip() {
        return new Path[] {
            // Collect Garden Pollen
            Paths.line(point(33, 7), point(11, 7))
                    .constant(angle(180)),
            // Return / Shot Check?
            Paths.line(point(11, 7), point(33, 7))
                    .reverseTangent(),
            // Direct Park
            Paths.line(point(33, 7), point(8.9, 90))
                    .heading(turn(180, 90)),
        };
    }

    public Path[] scoreTable1Tip() {
        return new Path[] {
            // waitShoot
            Paths.line(point(30, 131), point(46.5, 118))
                    .heading(turn(90, 90)),
            // getFlowerShoot
            Paths.line(point(46.5, 118), point(46.5, 127))
                    .tangent(),
            // park
            Paths.curve(point(46.5, 127), point(47.35659568837825, 111.96543624161073), point(10.415656091062816, 122.27920042716417))
                    .heading(turn(90, 0)),
        };
    }

    public Path[] directPark() {
        return new Path[] {
            // Direct Park
            Paths.line(point(6.72, 78.65503355704696), point(8.86040268456376, 122.46017703881999))
                    .constant(angle(90)),
        };
    }
}
