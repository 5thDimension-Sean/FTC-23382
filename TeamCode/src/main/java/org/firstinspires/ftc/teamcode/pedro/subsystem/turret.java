package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;


import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.TeleOpGuard;
import org.firstinspires.ftc.teamcode.pedro.NectarAim;

public class turret {
    private static final double RED_HIVE_LATERAL_OFFSET_IN = Constants.RED_HIVE_X_IN - Constants.BLUE_HIVE_X_IN;
    private DcMotorEx flywheel;
    public ServoImplEx turretServo;
    public ServoImplEx blocker;
    Limelight3A limelight;
    private final LimelightFrames visionFrames = new LimelightFrames();
    // BioBuzz tag positions along the row, in cluster member order.
    private static final double[] HIVE_TAG_ROW_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    private LLResult lastHiveResult;
    private double lastHiveFrame = Double.NaN;
    private boolean lastBlue;
    private HiveTarget.Row hiveSide = HiveTarget.Row.UNKNOWN;
    private boolean audienceCellTipped;
    private boolean scoringTableCellTipped;
    private double tableRoll = Double.NaN;

    public double tableRollDegrees() { return tableRoll; }
    public double hiveFrameTimestamp() { return lastHiveFrame; }

    private final HiveTarget target = new HiveTarget();

    public boolean selectAudience(Pose pose, Telemetry telemetry, boolean hint, String team, long now) {
        trackHive(pose, telemetry, hint, team);
        boolean blue = Constants.colorLeft.equals(team);
        if (!blue && !Constants.colorRight.equals(team)) target.reset();
        boolean audience = target.update(blue, hint, hiveSide, lastHiveFrame, now);
        telemetry.addData("AprilTag aim", "%s / %s", audience ? "Audience" : "Score table",
                target.confirmed() ? "Confirmed" : "Searching");
        return audience;
    }

    public void pauseTargeting() {
        clearHiveObservation();
        target.reset();
    }

    public boolean tagConfirmed() { return target.confirmed(); }

    public boolean tagAllowsFeed(boolean alreadyOpen, boolean audience, long now) {
        return target.permitsFeed(alreadyOpen, hiveObservationMissing() && !isHiveCellTipped(audience), now);
    }

    public String tagState() { return hiveSide.name(); }

    public void init(HardwareMap hardwareMap){
        initTracking(hardwareMap);

        blocker = hardwareMap.get(ServoImplEx.class, "blocker");
        blocker.setPwmRange(new PwmControl.PwmRange(500, 2500));

        initFlywheel(hardwareMap.get(DcMotorEx.class, "turret"));

    }

    public void initTracking(HardwareMap hardwareMap) {
        initRotation(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(LimelightFrames.PIPELINE);
    }

    public void initRotation(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(ServoImplEx.class, "turretServo");
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // The Axon overdrive adds one reversing gear mesh ahead of the turret ring.
        turretServo.setDirection(Servo.Direction.FORWARD);
    }

    void initFlywheel(DcMotorEx motor) {
        flywheel = motor;
        stopFlywheel();
        flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        setAutoFlywheelFeedforward(Constants.TURRET_FLYWHEEL_KF);
    }

    public void setAutoFlywheelFeedforward(double kF) {
        flywheel.setVelocityPIDFCoefficients(Constants.TURRET_FLYWHEEL_KP, Constants.TURRET_FLYWHEEL_KI,
                Constants.TURRET_FLYWHEEL_KD, kF);
    }

    public void useTeleOpFlywheelGains() {
        useTeleOpFlywheelGains(false);
    }

    public void useTeleOpFlywheelGains(boolean trial) {
        setTeleOpFlywheelFeedforward(Constants.TELEOP_FLYWHEEL_KF, trial);
    }

    public void setTeleOpFlywheelFeedforward(double kF, boolean trial) {
        flywheel.setVelocityPIDFCoefficients(trial ? Constants.TRIAL_FLYWHEEL_KP : Constants.TELEOP_FLYWHEEL_KP,
                Constants.TURRET_FLYWHEEL_KI, Constants.TELEOP_FLYWHEEL_KD, kF);
    }

    /** Reports the upright Hive cell and returns true when the audience side is confirmed upright. */
    public boolean trackHive(Pose pose, Telemetry telemetry) {
        return trackHive(pose, telemetry, true);
    }

    public boolean trackHive(Pose pose, Telemetry telemetry, boolean targetAudienceSide) {
        return trackHive(pose, telemetry, targetAudienceSide, Constants.selectedTeam);
    }

    public boolean trackHive(Pose pose, Telemetry telemetry, boolean targetAudienceSide, String targetTeam) {
        if (pose != null) {
            telemetry.addData("Robot pose (in, deg)", "%.1f, %.1f, %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        boolean blue = Constants.colorLeft.equals(targetTeam);
        if (!blue && !Constants.colorRight.equals(targetTeam)) {
            clearHiveObservation();
            telemetry.addData("Upright goal", "Unknown - select alliance during INIT");
            return false;
        }
        LLResult result = visionFrames.freshResult(limelight);
        if (result == null) {
            clearHiveObservation();
            telemetry.addData("Upright goal", "Unknown - waiting for fresh AprilTags on pipeline 0");
            return false;
        }
        if (result.getTimestamp() != lastHiveFrame || blue != lastBlue) {
            hiveSide = identifyUprightCell(result, blue);
            lastHiveFrame = result.getTimestamp();
            lastBlue = blue;
        }
        lastHiveResult = result;
        telemetry.addData("Upright goal", "%s / %s", targetTeam, hiveSide);
        return isHiveCellUpright(targetAudienceSide);
    }

    /** Only the latest successful tracking update can confirm an upright cell. */
    public boolean isHiveCellUpright(boolean targetAudienceSide) {
        return lastHiveResult != null
                && hiveSide == (targetAudienceSide ? HiveTarget.Row.AUDIENCE : HiveTarget.Row.SCORING_TABLE);
    }

    public boolean isHiveCellTipped(boolean targetAudienceSide) {
        return targetAudienceSide ? audienceCellTipped : scoringTableCellTipped;
    }

    /** Distinguish a missing observation from an opposing or conflicting tag row. */
    public boolean hiveObservationMissing() {
        return lastHiveResult == null || hiveSide == HiveTarget.Row.UNKNOWN;
    }

    private void clearHiveObservation() {
        hiveSide = HiveTarget.Row.UNKNOWN;
        lastHiveResult = null;
        lastHiveFrame = Double.NaN;
        audienceCellTipped = false;
        scoringTableCellTipped = false;
        tableRoll = Double.NaN;
    }

    /** Use only red scoring-table IDs, with the scoring row ordered along -X. */
    public void observeRedTable(NectarAim aim, Pose pivot, Pose goal, long now) {
        observeRedRow(aim, pivot, goal, false, now);
    }

    public void observeRedRow(NectarAim aim, Pose pivot, Pose goal, boolean audience, long now) {
        if (lastBlue || !isHiveCellUpright(audience) || !Constants.LIMELIGHT_ROTATES_WITH_TURRET) return;
        Pose row = Constants.uprightTagRow(audience, false);
        double pitch = Math.toRadians(Constants.LIMELIGHT_PITCH_UP_DEG);
        int count = 0;
        double sum = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        for (FiducialResult tag : lastHiveResult.getFiducialResults()) {
            int member = tag.getFiducialId() - HiveTarget.firstId(false, audience);
            if (member < 0 || member >= HIVE_TAG_ROW_OFFSETS_IN.length) continue;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position pos = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (!(pos.z > 0)) continue;
            double forward = Constants.LIMELIGHT_RADIUS_MM / 25.4
                    + pos.z * Math.cos(pitch) + pos.y * Math.sin(pitch);
            double tagX = row.x() + (audience ? 1 : -1) * HIVE_TAG_ROW_OFFSETS_IN[member];
            double error = NectarAim.error(tagX - pivot.x(),
                    row.y() - pivot.y(), goal.x() - pivot.x(), goal.y() - pivot.y(), forward, -pos.x);
            if (!Double.isFinite(error)) continue;
            min = Math.min(min, error);
            max = Math.max(max, error);
            sum += error;
            count++;
        }
        aim.observe(lastHiveFrame, count > 0 && max - min <= 4 ? sum / count : Double.NaN, now);
    }

    public HiveAimObservation observeHiveAimPoint(Pose robotPose) {
        if (lastHiveResult == null || (hiveSide != HiveTarget.Row.AUDIENCE && hiveSide != HiveTarget.Row.SCORING_TABLE)) {
            return null;
        }
        boolean audienceSide = hiveSide == HiveTarget.Row.AUDIENCE;
        int firstId = HiveTarget.firstId(lastBlue, audienceSide);
        Position[] tags = new Position[HIVE_TAG_ROW_OFFSETS_IN.length];
        int first = tags.length;
        int last = -1;
        for (FiducialResult tag : lastHiveResult.getFiducialResults()) {
            int member = tag.getFiducialId() - firstId;
            if (member < 0 || member >= tags.length) {
                continue;
            }
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) {
                continue;
            }
            Position position = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (!Double.isFinite(position.x) || !Double.isFinite(position.y) || !Double.isFinite(position.z)
                    || position.z <= 0) {
                continue;
            }
            tags[member] = position;
            first = Math.min(first, member);
            last = Math.max(last, member);
        }
        if (first >= last) {
            return null;
        }

        // Interpolate the center of the tag row from the widest observed pair.
        Position a = tags[first];
        Position b = tags[last];
        double separation = HIVE_TAG_ROW_OFFSETS_IN[last] - HIVE_TAG_ROW_OFFSETS_IN[first];
        double measured = Math.hypot(Math.hypot(b.x - a.x, b.y - a.y), b.z - a.z);
        if (measured < 0.6 * separation || measured > 1.4 * separation) {
            return null;
        }
        double fraction = -HIVE_TAG_ROW_OFFSETS_IN[first] / separation;
        double right = a.x + fraction * (b.x - a.x);
        double down = a.y + fraction * (b.y - a.y);
        double depth = a.z + fraction * (b.z - a.z);
        // Camera space is right/down/depth. Level the pitched lens before applying turret yaw.
        double pitch = Math.toRadians(Constants.LIMELIGHT_PITCH_UP_DEG);
        double horizontal = depth * Math.cos(pitch) + down * Math.sin(pitch);
        if (horizontal < 2) return null;
        double forward = Constants.LIMELIGHT_FORWARD_MM / 25.4 + horizontal;
        double left = -Constants.LIMELIGHT_RIGHT_MM / 25.4 - right;
        Pose aimPoint = projectHiveAimPoint(robotPose, forward, left);
        double cameraHeading = robotPose.heading() + (Constants.LIMELIGHT_ROTATES_WITH_TURRET
                ? Math.toRadians(commandedAngleDegrees()) : 0);
        double fieldRight = TeleOpGuard.fieldRight(cameraHeading, audienceSide, separation,
                b.x - a.x, b.y - a.y, b.z - a.z, pitch);
        return new HiveAimObservation(aimPoint, audienceSide, lastHiveFrame, fieldRight);
    }

    private Pose projectHiveAimPoint(Pose robotPose, double forward, double left) {
        if (!Constants.LIMELIGHT_ROTATES_WITH_TURRET) {
            return robotPose.compose(new Pose(forward, left));
        }
        double pivotForward = Constants.TURRET_PIVOT_FORWARD_IN;
        double pivotLeft = Constants.TURRET_PIVOT_LEFT_IN;
        // Robot-space camera calibration is measured with the turret centered.
        return robotPose.compose(new Pose(pivotForward, pivotLeft, Math.toRadians(commandedAngleDegrees())))
                .compose(new Pose(forward - pivotForward, left - pivotLeft));
    }

    public static final class HiveAimObservation {
        public final Pose point;
        public final boolean audienceSide;
        public final double timestamp;

        public final double fieldRight;

        private HiveAimObservation(Pose point, boolean audienceSide, double timestamp, double fieldRight) {
            this.fieldRight = fieldRight;
            this.point = point;
            this.audienceSide = audienceSide;
            this.timestamp = timestamp;
        }
    }

    private HiveTarget.Row identifyUprightCell(LLResult result, boolean blue) {
        // Each alliance has two clusters of four tags. Blue's first cluster faces the audience.
        final int audience = 0, scoringTable = 1;
        boolean[] upright = new boolean[2];
        boolean[] inverted = new boolean[2];
        double minimumRoll = Double.POSITIVE_INFINITY;
        for (FiducialResult tag : result.getFiducialResults()) {
            HiveTarget.Row row = HiveTarget.rowForId(blue, tag.getFiducialId());
            if (row == HiveTarget.Row.UNKNOWN) continue;
            int cell = row == HiveTarget.Row.AUDIENCE ? audience : scoringTable;
            Pose3D tagPose = tag.getTargetPoseCameraSpace();
            if (tagPose == null || !(tagPose.getPosition().z > 0)) {
                continue;
            }
            // Same viewing-axis roll convention and ambiguity band as HiveOpeningVision.
            YawPitchRollAngles angles = tagPose.getOrientation();
            double x = angles.getRoll(AngleUnit.RADIANS);
            double y = angles.getPitch(AngleUnit.RADIANS);
            double z = angles.getYaw(AngleUnit.RADIANS);
            double roll = Math.abs(Math.toDegrees(Math.atan2(Math.sin(z) * Math.cos(y),
                    Math.sin(z) * Math.sin(y) * Math.sin(x) + Math.cos(z) * Math.cos(x))));
            // Use the least tilted scoring tag so an upright member vetoes a bad pose.
            if (cell == scoringTable) minimumRoll = Math.min(minimumRoll, roll);
            if (roll < 80) {
                upright[cell] = true;
            } else if (roll > 100) {
                inverted[cell] = true;
            }
        }
        tableRoll = Double.isFinite(minimumRoll) ? minimumRoll : Double.NaN;
        audienceCellTipped = inverted[audience] && !upright[audience];
        scoringTableCellTipped = inverted[scoringTable] && !upright[scoringTable];
        return HiveTarget.classify(upright[audience], inverted[audience],
                upright[scoringTable], inverted[scoringTable]);
    }

    private static final double MANUAL_TURRET_STEP_DEG = 4.5;
    // Seconds of robot-rotation lead to cancel servo/loop lag.
    private static final double AIM_LEAD_SEC = 0.08;
    private static final double TELEOP_LEAD_SEC = 0.12;
    private double lastHeading = Double.NaN;
    private long lastAimNanos;
    private double headingRate;

    /**
     * Points the turret at the HIVE from odometry: bearing = atan2(dy, dx) in the start-relative frame, minus the robot heading, converted to a servo position.
     */
    public void aimAtGoal(Pose pose, Telemetry telemetry) {
        aimAtGoal(pose, 0, telemetry);
    }

    public void aimAtGoal(Pose pose, double trimDegrees, Telemetry telemetry) {
        aimAtGoal(pose, trimDegrees, Double.NaN, telemetry);
    }

    public void aimAtGoal(Pose pose, double trimDegrees, double yawRate, Telemetry telemetry) {
        // Start facing the Hive on the blue line. Keep the signed spacing between the measured centers.
        Pose target = standaloneGoal();
        aimAtPoint(pose, target.x(), target.y(), trimDegrees, yawRate, telemetry);
    }

    public Pose standaloneGoal() {
        return new Pose(48.0, Constants.isBlue() ? 0.0 : RED_HIVE_LATERAL_OFFSET_IN);
    }

    public void aimAtHive(Pose fieldPose, boolean audienceSide, Telemetry telemetry) {
        aimAtHive(fieldPose, audienceSide, 0, telemetry);
    }

    public void aimAtHive(Pose fieldPose, boolean audienceSide, double trimDegrees, Telemetry telemetry) {
        aimAtFieldPoint(fieldPose, Constants.hiveCellTarget(audienceSide), trimDegrees, telemetry);
    }

    public void aimAtFieldPoint(Pose fieldPose, Pose target, double trimDegrees, Telemetry telemetry) {
        aimAtFieldPoint(fieldPose, target, trimDegrees, Double.NaN, telemetry);
    }

    public void aimAtFieldPoint(Pose fieldPose, Pose target, double trimDegrees, double yawRate,
                                Telemetry telemetry) {
        aimAtPointFromPivot(Constants.turretPivot(fieldPose), target, trimDegrees, yawRate, telemetry);
    }

    public void aimAtPointFromPivot(Pose pivot, Pose target, double trimDegrees, double yawRate,
                                    Telemetry telemetry) {
        aimAtPoint(pivot, target.x(), target.y(), trimDegrees, yawRate, telemetry);
    }

    private void aimAtPoint(Pose pose, double goalX, double goalY, double trimDegrees, double yawRate, Telemetry telemetry) {
        aimAtPoint(pose, goalX, goalY, trimDegrees, yawRate, telemetry, false);
    }

    public void aimTeleOp(Pose pivot, Pose target, double trim, double yawRate, boolean still, Telemetry telemetry) {
        aimAtPoint(pivot, target.x(), target.y(), trim, still ? 0 : yawRate, telemetry, still);
    }

    private void aimAtPoint(Pose pose, double goalX, double goalY, double trimDegrees, double yawRate,
                            Telemetry telemetry, boolean still) {
        telemetry.addData("Turret aim source", "Pinpoint");
        double fieldBearing = Math.atan2(goalY - pose.y(), goalX - pose.x());
        double heading = pose.heading();

        // Prefer direct Pinpoint yaw rate. Autonomous callers can still use heading differences.
        long now = System.nanoTime();
        if (Double.isFinite(yawRate)) {
            headingRate = yawRate;
        } else if (!Double.isNaN(lastHeading)) {
            double dt = (now - lastAimNanos) / 1e9;
            if (dt > 0.001) {
                headingRate = AngleUnit.normalizeRadians(heading - lastHeading) / dt;
            }
        }
        lastHeading = heading;
        lastAimNanos = now;

        double lead = Double.isFinite(yawRate)
                ? Math.max(-Math.PI / 6, Math.min(Math.PI / 6, headingRate * TELEOP_LEAD_SEC))
                : headingRate * AIM_LEAD_SEC;
        double relative = Math.toDegrees(AngleUnit.normalizeRadians(
                fieldBearing - (heading + lead))) + trimDegrees;
        double previous = commandedAngleDegrees();
        relative = TeleOpGuard.aim(TurretTravel.nearest(relative, previous), previous, still);
        // 0.5 points straight ahead. Increasing servo position turns right.
        double clipped = TurretTravel.servoPosition(relative);
        turretServo.setPosition(clipped);
        String limitStatus = "";
        if (Math.abs(relative) >= TurretTravel.LIMIT) {
            limitStatus = " (LIMIT)";
        }
        telemetry.addData("Turret aim", "goal (%.1f, %.1f) turret %.1f deg -> servo %.3f%s",
                goalX, goalY, relative, clipped, limitStatus);
        telemetry.addData("Turret heading lead (deg)", "%.2f", Math.toDegrees(lead));
    }

    public double clampTurretAngleDegrees(double angle) {
        double limit = TurretTravel.LIMIT;
        return Math.max(-limit, Math.min(limit, angle));
    }

    public void setTurretAngleDegrees(double angle) {
        turretServo.setPosition(TurretTravel.servoPosition(angle));
        lastHeading = Double.NaN;
        headingRate = 0;
    }

    public double commandedAngleDegrees() {
        return TurretTravel.angleDegrees(turretServo.getPosition());
    }

    public void setVisionPolling(boolean enabled) {
        if (enabled) limelight.start();
        else limelight.pause();
    }

    public void stopTracking() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    /**
     * Sets the flywheel's target velocity in encoder ticks per second.
     *
     * @param ticksPerSecond Signed target velocity. Use 0 to stop the flywheel.
     */
    public void setFlywheelVelocity(double ticksPerSecond) {
        // Ramp the setpoint upward so the PID doesn't overshoot on spin-up; drops apply immediately.
        long now = System.nanoTime();
        double dt = Math.min((now - lastFlywheelNanos) / 1e9, 0.1);
        lastFlywheelNanos = now;
        if (ticksPerSecond <= rampedTarget) {
            rampedTarget = ticksPerSecond;
        } else {
            rampedTarget = Math.min(ticksPerSecond, rampedTarget + FLYWHEEL_RAMP_TPS2 * dt);
        }
        flywheel.setVelocity(rampedTarget);
    }

    public void setTeleOpVelocity(double requested, double measured) {
        if (rampedTarget == 0 && requested > 0) {
            rampedTarget = TeleOpGuard.restart(requested, measured);
        }
        setFlywheelVelocity(requested);
    }

    void stopFlywheel() {
        flywheel.setPower(0);
        rampedTarget = 0;
        lastFlywheelNanos = System.nanoTime();
    }

    public double flywheelSetpointTps() {
        return rampedTarget;
    }

    // Max upward setpoint change in ticks/s per second. Lower = gentler spin-up, slower to reach speed.
    private static final double FLYWHEEL_RAMP_TPS2 = 3000.0;
    private double rampedTarget = 0;
    private long lastFlywheelNanos = System.nanoTime();

    public double flywheelCurrentAmps() {
        return flywheel.getCurrent(CurrentUnit.AMPS);
    }

    /** Returns the encoder-measured flywheel velocity in ticks per second. */
    public double getFlywheelVelocity() {
        return flywheel.getVelocity();
    }

    /**
     * Moves the blocker servo to a predefined position.
     *
     * @param position "open" (0.17) or "close" (0.47), case-insensitive.
     */
    public void moveBlocker(String position){
        if(position.equalsIgnoreCase("open")){
            blocker.setPosition(0.25);
        } else if(position.equalsIgnoreCase("close")){
            blocker.setPosition(0.47);
        }
    }
    /**
     * Jog the turret one manual step within its travel limits.
     *
     * @param direction 0 to go left, 1 to go right.
     */
    public void moveTurretManual(int direction){
        if(direction == 0){
            setTurretAngleDegrees(commandedAngleDegrees() + MANUAL_TURRET_STEP_DEG);
        }else if(direction == 1){
            setTurretAngleDegrees(commandedAngleDegrees() - MANUAL_TURRET_STEP_DEG);
        }
    }
    /**
     * Incrementally adjusts the blocker servo position by 0.01 per call.
     *
     * @param direction 0 to go left, 1 to go right.
     */
    public void moveBlockerManual(int direction){
        if(direction == 0){
            blocker.setPosition(blocker.getPosition()-0.005);
        }else if(direction == 1){
            blocker.setPosition(blocker.getPosition()+0.005);
        }
    }
}
