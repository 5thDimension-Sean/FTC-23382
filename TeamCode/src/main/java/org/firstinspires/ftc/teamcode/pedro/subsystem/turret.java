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
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;


import org.firstinspires.ftc.teamcode.pedro.Constants;

public class turret {
    private static final double RED_HIVE_LATERAL_OFFSET_IN = -25.5;
    private DcMotorEx flywheel;
    public ServoImplEx linkage;
    public ServoImplEx turretServo;
    public ServoImplEx blocker;
    Limelight3A limelight;
    private final LimelightFrames visionFrames = new LimelightFrames();
    private double lastHiveFrame = Double.NaN;
    private boolean lastBlue;
    private HiveSide hiveSide;
    private boolean audienceCellTipped;
    private boolean scoringTableCellTipped;

    private enum HiveSide {
        AUDIENCE("Backward (audience side)"),
        SCORING_TABLE("Forward (scoring-table side)"),
        AMBIGUOUS("Unknown - both cells appear upright"),
        UNKNOWN("Unknown - no clear upright cell");

        final String label;

        HiveSide(String label) {
            this.label = label;
        }
    }


    public void init(HardwareMap hardwareMap){
        initTracking(hardwareMap);

        linkage = hardwareMap.get(ServoImplEx.class, "linkage");
        linkage.setPwmRange(new PwmControl.PwmRange(500, 2500));
        moveLink("open");

        blocker = hardwareMap.get(ServoImplEx.class, "blocker");
        blocker.setPwmRange(new PwmControl.PwmRange(500, 2500));

        initFlywheel(hardwareMap.get(DcMotorEx.class, "turret"));
    }

    public void initTracking(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(ServoImplEx.class, "turretServo");
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turretServo.setDirection(Servo.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(LimelightFrames.PIPELINE);
    }

    void initFlywheel(DcMotorEx motor) {
        flywheel = motor;
        stopFlywheel();
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocityPIDFCoefficients(Constants.TURRET_FLYWHEEL_KP, Constants.TURRET_FLYWHEEL_KI,
                Constants.TURRET_FLYWHEEL_KD, Constants.TURRET_FLYWHEEL_KF);
    }

    /** Reports the upright Hive cell and returns true when the audience side is confirmed upright. */
    public boolean trackHive(Pose pose, Telemetry telemetry) {
        return trackHive(pose, telemetry, true);
    }

    public boolean trackHive(Pose pose, Telemetry telemetry, boolean targetAudienceSide) {
        if (pose != null) {
            telemetry.addData("Pinpoint (in, deg)", "%.1f, %.1f, %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        boolean blue = Constants.isBlue();
        if (!blue && !Constants.colorRight.equals(Constants.selectedTeam)) {
            clearTippedCells();
            telemetry.addData("Upright goal", "Unknown - select alliance during INIT");
            return false;
        }
        LLResult result = visionFrames.freshResult(limelight);
        if (result == null) {
            clearTippedCells();
            telemetry.addData("Upright goal", "Unknown - waiting for fresh AprilTags on pipeline 0");
            return false;
        }
        if (result.getTimestamp() != lastHiveFrame || blue != lastBlue) {
            hiveSide = identifyUprightCell(result, blue);
            lastHiveFrame = result.getTimestamp();
            lastBlue = blue;
        }
        telemetry.addData("Upright goal", "%s / %s", Constants.selectedTeam, hiveSide.label);
        return hiveSide == (targetAudienceSide ? HiveSide.AUDIENCE : HiveSide.SCORING_TABLE);
    }

    public boolean isHiveCellTipped(boolean targetAudienceSide) {
        return targetAudienceSide ? audienceCellTipped : scoringTableCellTipped;
    }

    private void clearTippedCells() {
        lastHiveFrame = Double.NaN;
        audienceCellTipped = false;
        scoringTableCellTipped = false;
    }

    private HiveSide identifyUprightCell(LLResult result, boolean blue) {
        // Each alliance has two clusters of four tags. Blue's first cluster faces the audience.
        int firstId = 30;
        int audience = 1;
        if (blue) {
            firstId = 38;
            audience = 0;
        }
        boolean[] upright = new boolean[2];
        boolean[] inverted = new boolean[2];
        for (FiducialResult tag : result.getFiducialResults()) {
            int member = tag.getFiducialId() - firstId;
            if (member < 0 || member >= 8) {
                continue;
            }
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
            int cell = member / 4;
            if (roll < 80) {
                upright[cell] = true;
            } else if (roll > 100) {
                inverted[cell] = true;
            }
        }
        int scoringTable = 1 - audience;
        audienceCellTipped = inverted[audience] && !upright[audience];
        scoringTableCellTipped = inverted[scoringTable] && !upright[scoringTable];
        boolean audienceUp = upright[audience] && !inverted[audience];
        boolean scoringUp = upright[scoringTable] && !inverted[scoringTable];
        if (audienceUp && scoringUp) {
            return HiveSide.AMBIGUOUS;
        }
        if (audienceUp) {
            return HiveSide.AUDIENCE;
        }
        if (scoringUp) {
            return HiveSide.SCORING_TABLE;
        }
        return HiveSide.UNKNOWN;
    }

    // goBILDA turret mount: 5-turn servo (1800 deg) driving the turret through this gear ratio.
    // If the turret still under-rotates, RAISE this; if it over-rotates, LOWER it.
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_FREEDOM_DEG = 340.0; // total travel, centered on straight ahead
    private static final double TURRET_DEGREES_PER_SERVO_UNIT = 1800.0 / TURRET_GEAR_RATIO;
    private static final double SERVO_HALF_RANGE = TURRET_FREEDOM_DEG / 2.0 / TURRET_DEGREES_PER_SERVO_UNIT;
    // Seconds of robot-rotation lead to cancel servo/loop lag.
    private static final double AIM_LEAD_SEC = 0.08;
    private double lastHeading = Double.NaN;
    private long lastAimNanos;
    private double headingRate;

    /**
     * Points the turret at the HIVE from odometry: bearing = atan2(dy, dx) in the start-relative frame, minus the robot heading, converted to a servo position.
     */
    public void aimAtGoal(Pose pose, Telemetry telemetry) {
        // Start facing the Hive on the blue line. The red Hive is 25.5 inches to the right.
        aimAtPoint(pose, 48.0, Constants.isBlue() ? 0.0 : RED_HIVE_LATERAL_OFFSET_IN, 0, telemetry);
    }

    public void aimAtHive(Pose fieldPose, boolean audienceSide, Telemetry telemetry) {
        aimAtHive(fieldPose, audienceSide, 0, telemetry);
    }

    public void aimAtHive(Pose fieldPose, boolean audienceSide, double trimDegrees, Telemetry telemetry) {
        Pose target = Constants.hiveCellTarget(audienceSide);
        Pose pivot = fieldPose.compose(new Pose(Constants.TURRET_PIVOT_FORWARD_IN, Constants.TURRET_PIVOT_LEFT_IN));
        aimAtPoint(pivot, target.x(), target.y(), trimDegrees, telemetry);
    }

    private void aimAtPoint(Pose pose, double goalX, double goalY, double trimDegrees, Telemetry telemetry) {
        double fieldBearing = Math.atan2(goalY - pose.y(), goalX - pose.x());
        double heading = pose.heading();

        // Estimate heading rate so the servo is commanded slightly ahead of the robot's rotation.
        long now = System.nanoTime();
        if (!Double.isNaN(lastHeading)) {
            double dt = (now - lastAimNanos) / 1e9;
            if (dt > 0.001) {
                headingRate = AngleUnit.normalizeRadians(heading - lastHeading) / dt;
            }
        }
        lastHeading = heading;
        lastAimNanos = now;

        double relative = Math.toDegrees(AngleUnit.normalizeRadians(
                fieldBearing - (heading + headingRate * AIM_LEAD_SEC))) + trimDegrees;
        // 0.5 points straight ahead. Increasing servo position turns right.
        double target = 0.5 - relative / TURRET_DEGREES_PER_SERVO_UNIT;
        double clipped = limitTurretPosition(target);
        turretServo.setPosition(clipped);
        String limitStatus = "";
        if (clipped != target) {
            limitStatus = " (LIMIT)";
        }
        telemetry.addData("Turret aim", "goal (%.1f, %.1f) turret %.1f deg -> servo %.3f%s",
                goalX, goalY, relative, clipped, limitStatus);
        telemetry.addData("Turret heading lead (deg)", "%.2f", Math.toDegrees(headingRate * AIM_LEAD_SEC));
    }

    private static double limitTurretPosition(double position) {
        return Math.max(0.5 - SERVO_HALF_RANGE, Math.min(0.5 + SERVO_HALF_RANGE, position));
    }

    public void setTurretAngleDegrees(double angle) {
        turretServo.setPosition(limitTurretPosition(0.5 - angle / TURRET_DEGREES_PER_SERVO_UNIT));
        lastHeading = Double.NaN;
        headingRate = 0;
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

    void stopFlywheel() {
        flywheel.setPower(0);
        rampedTarget = 0;
        lastFlywheelNanos = System.nanoTime();
    }

    double flywheelSetpointTps() {
        return rampedTarget;
    }

    // Max upward setpoint change in ticks/s per second. Lower = gentler spin-up, slower to reach speed.
    private static final double FLYWHEEL_RAMP_TPS2 = 3000.0;
    private double rampedTarget = 0;
    private long lastFlywheelNanos = System.nanoTime();

    /** Returns the encoder-measured flywheel velocity in ticks per second. */
    public double getFlywheelVelocity() {
        return flywheel.getVelocity();
    }

    /**
     * Moves the linkage servo to a predefined position.
     *
     * @param position "open" (0.61.0) or "close" (0.0), case-insensitive.
     */
    public void moveLink(String position){
        if(position.equalsIgnoreCase("open")){
            linkage.setPosition(0.61);
        } else if(position.equalsIgnoreCase("close")){
            linkage.setPosition(0.0);
        }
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
     * Incrementally adjusts the linkage servo position by 0.01 per call.
     *
     * @param direction 0 to decrease position, 1 to increase position.
     */
    public void moveLinkManual(int direction){
        if(direction == 0){
            linkage.setPosition(linkage.getPosition()-0.005);
        }else if(direction == 1){
            linkage.setPosition(linkage.getPosition()+0.005);
        }
    }
    /**
     * Incrementally adjusts the turret servo position by 0.005 per call within its travel limits.
     *
     * @param direction 0 to go left, 1 to go right.
     */
    public void moveTurretManual(int direction){
        if(direction == 0){
            turretServo.setPosition(limitTurretPosition(turretServo.getPosition() - 0.005));
        }else if(direction == 1){
            turretServo.setPosition(limitTurretPosition(turretServo.getPosition() + 0.005));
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
