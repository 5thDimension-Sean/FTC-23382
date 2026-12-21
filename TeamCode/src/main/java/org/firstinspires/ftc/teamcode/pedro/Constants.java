package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static final String colorLeft = "BLUE";
    public static final String colorRight = "RED";
    public static String selectedTeam = "UNSELECTED";
    public static final double FIELD_CENTER_IN = 72;
    public static final Pose BLUE_FIELD_ROTATION = new Pose(2 * FIELD_CENTER_IN, 2 * FIELD_CENTER_IN, Math.PI);
    // Use the Hive center coordinates directly. Mirror only Y across the field centerline.
    public static final double RED_HIVE_X_IN = 57.5;
    public static final double BLUE_HIVE_X_IN = 84.5;
    private static final double AUDIENCE_HIVE_Y_IN = 53.0;
    public static final double FLYWHEEL_TARGET_TPS = 1400;
    public static final double CORNER_FLYWHEEL_TARGET_TPS = 1550;
    private static final double CORNER_ZONE_IN = 48;
    public static final double RED_AUDIENCE_START_X_IN = 32;
    public static final double RED_AUDIENCE_START_Y_IN = 6.75;
    public static final double FLYWHEEL_MIN_FEED_TPS = 1400;
    public static final double POLLEN_FLYWHEEL_TARGET_TPS = FLYWHEEL_TARGET_TPS - 100;
    public static final double TURRET_FLYWHEEL_KP = 10.0;
    public static final double TURRET_FLYWHEEL_KI = 0.1;
    public static final double TURRET_FLYWHEEL_KD = 2.0;
    public static final double TURRET_FLYWHEEL_KF = 13.6;
    // Legacy TeleOp and tuner baseline.
    public static final double TELEOP_FLYWHEEL_KP = 36.0;
    // Shared by the promoted Hive driver mode and both Audience 3TIP autos.
    public static final double TRIAL_FLYWHEEL_KP = 42.0;
    public static final double TELEOP_FLYWHEEL_KD = 0.0;
    public static final double TELEOP_FLYWHEEL_KF = 13.2;
    // The Limelight's robot-space pose must be calibrated with the turret straight ahead.
    // Set false for a camera that is fixed to the chassis.
    public static final boolean LIMELIGHT_ROTATES_WITH_TURRET = true;
    // Centered lens relative to robot center at floor level. Mirror this pose on the Limelight.
    public static final double LIMELIGHT_FORWARD_MM = 6.65447;
    public static final double LIMELIGHT_RIGHT_MM = 0.175;
    public static final double LIMELIGHT_UP_MM = 348.45573;
    public static final double LIMELIGHT_PITCH_UP_DEG = 45;
    public static final double LIMELIGHT_RADIUS_MM = 34.71248;
    // CAD pivot is 28.058 mm behind center. Keep the full precision from the lens and radius.
    public static final double TURRET_PIVOT_FORWARD_MM = LIMELIGHT_FORWARD_MM - LIMELIGHT_RADIUS_MM;
    public static final double TURRET_PIVOT_UP_MM = 205.446;
    // Pedro's planar transform uses forward/left in inches.
    public static final double TURRET_PIVOT_FORWARD_IN = TURRET_PIVOT_FORWARD_MM / 25.4;
    public static final double TURRET_PIVOT_LEFT_IN = -LIMELIGHT_RIGHT_MM / 25.4;
    private static String teleOpAutoAlliance;

    /** Blue side tracks the blue AprilTags (IDs 38-45); red side tracks the red tags (IDs 30-37). */
    public static boolean isBlue() {
        return colorLeft.equals(selectedTeam);
    }

    public static Pose hiveCellTarget(boolean audienceSide) {
        return hiveCellTarget(audienceSide, isBlue());
    }

    public static Pose hiveCellTarget(boolean audienceSide, boolean blue) {
        double x = blue ? BLUE_HIVE_X_IN : RED_HIVE_X_IN;
        double y = audienceSide ? AUDIENCE_HIVE_Y_IN : 2 * FIELD_CENTER_IN - AUDIENCE_HIVE_Y_IN;
        return new Pose(x, y);
    }

    // Center of the raised sticker row, not the scoring opening. See tools/biobuzz_fmaps.py.
    public static Pose uprightTagRow(boolean audienceSide, boolean blue) {
        return new Pose(FIELD_CENTER_IN + (blue ? 12.75 : -12.75),
                FIELD_CENTER_IN + (audienceSide ? -13.1065 : 13.1065));
    }

    public static Pose turretPivot(Pose pose) {
        return pose.compose(new Pose(TURRET_PIVOT_FORWARD_IN, TURRET_PIVOT_LEFT_IN));
    }

    public static double flywheelTargetTps(Pose fieldPose) {
        // Auto only has a field pose. Keep its existing zone presets until its
        // field coordinates have been aligned to the ball-to-Hive tape marks.
        return zoneTargetTps(fieldPose) + redAudienceBoostTps(fieldPose);
    }

    public static double redAudienceBoostTps(Pose fieldPose) {
        if (!colorRight.equals(selectedTeam)) return 0;
        double distance = Math.hypot(fieldPose.x() - RED_AUDIENCE_START_X_IN,
                fieldPose.y() - RED_AUDIENCE_START_Y_IN);
        // Full boost within 6 inches, then taper to zero at 12 inches.
        if (!Double.isFinite(distance) || distance >= 12) return 0;
        return distance <= 6 ? 20 : 20 * (12 - distance) / 6;
    }

    public static double zoneTargetTps(Pose fieldPose) {
        double fromCenterX = Math.abs(fieldPose.x() - FIELD_CENTER_IN);
        double fromCenterY = Math.abs(fieldPose.y() - FIELD_CENTER_IN);
        double cornerBoundary = FIELD_CENTER_IN - CORNER_ZONE_IN;
        boolean inCorner = fromCenterX >= cornerBoundary && fromCenterX <= FIELD_CENTER_IN
                && fromCenterY >= cornerBoundary && fromCenterY <= FIELD_CENTER_IN;
        return inCorner ? CORNER_FLYWHEEL_TARGET_TPS : FLYWHEEL_TARGET_TPS;
    }

    public static Follower create(HardwareMap h) {
        teleOpAutoAlliance = null;
        return create(h, new PinpointLocalizer(h, localizerConfig));
    }

    public static Follower createForTeleOp(HardwareMap h) {
        // Pinpoint continues reporting the field pose established by autonomous.
        PinpointLocalizer pinpoint = new PinpointLocalizer(h, pinpointConfig(PinpointLocalizer.ResetMode.NONE));
        return create(h, new TeleOpLocalizer(pinpoint));
    }

    public static void setTeleOpAutoAlliance(String alliance) {
        teleOpAutoAlliance = alliance;
    }

    public static String getTeleOpAutoAlliance() {
        return teleOpAutoAlliance;
    }

    private static Follower create(HardwareMap h, Localizer localizer) {
        return new Follower(
                localizer,
                new Mecanum(h, drivetrainConfig) {
                    // Pedro restores FLOAT during each autonomous drive update.
                    // Keep all four match motors braking, including at path stops.
                    @Override
                    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior ignored) {
                        super.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                    }
                },
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.manualBrakeMode.set(true);
        c.frontLeftName.set("frontleft");
        c.frontRightName.set("frontright");
        c.backLeftName.set("backleft");
        c.backRightName.set("backright");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = pinpointConfig(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);

    private static PinpointConfig pinpointConfig(PinpointLocalizer.ResetMode resetMode) {
        return new PinpointConfig(c -> {
            c.resetMode.set(resetMode);
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(3.25492126); // Forward pod is left of center when viewed from above.
            c.yPodOffset.set(-4.293885);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
    }
    //fix
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2978994700142801);
                Controller secondaryTranslationalForward = Controller.proportional(0.1100658941498359);
                Controller primaryTranslationalLateral = Controller.proportional(0.4625353686305161);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17089445953630375);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012321121728240774));
                c.brake.set(Controller.proportionalFeedforward(0.010472953469004658));

                c.headingFeedback.set(Controller.proportional(4.5164819541747185));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04605288340157628, 0.0062637415200167005));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0912728664979455, 0.06993320184474451));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016735900735004115, 0.0016920938253397032));

                c.maxAchievableForwardVelocity.set(80.48659911442338);
                c.maxAchievableStrafeVelocity.set(66.2776293862992);
                c.naturalForwardDeceleration.set(29.063312389709523);
                c.naturalStrafeDeceleration.set(64.81251269827247);
            }
    );
}
