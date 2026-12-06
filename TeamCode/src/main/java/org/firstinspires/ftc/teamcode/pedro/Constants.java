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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static final String colorLeft = "BLUE";
    public static final String colorRight = "RED";
    public static String selectedTeam = "UNSELECTED";
    public static final Pose RED_HIVE_AIM_ORIGIN = new Pose(31.5, 6.5, Math.PI / 2);
    public static final double FLYWHEEL_TARGET_TPS = 1450;
    public static final double FLYWHEEL_MIN_FEED_TPS = FLYWHEEL_TARGET_TPS - 25;
    public static final double POLLEN_FLYWHEEL_TARGET_TPS = FLYWHEEL_TARGET_TPS - 100;
    // The Limelight's robot-space pose must be calibrated with the turret straight ahead.
    // Set false for a camera that is fixed to the chassis.
    public static final boolean LIMELIGHT_ROTATES_WITH_TURRET = true;
    // Turret rotation axis relative to the Pinpoint tracking origin, in inches.
    public static final double TURRET_PIVOT_FORWARD_IN = 0;
    public static final double TURRET_PIVOT_LEFT_IN = 0;
    private static Pose teleOpAimOrigin;

    /** Blue side tracks the blue AprilTags (IDs 38-45); red side tracks the red tags (IDs 30-37). */
    public static boolean isBlue() {
        return colorLeft.equals(selectedTeam);
    }


    public static Follower create(HardwareMap h) {
        teleOpAimOrigin = null;
        return create(h, new PinpointLocalizer(h, localizerConfig));
    }

    public static Follower createForTeleOp(HardwareMap h) {
        // Pinpoint continues reporting the field pose established by autonomous.
        PinpointLocalizer pinpoint = new PinpointLocalizer(h, pinpointConfig(PinpointLocalizer.ResetMode.NONE));
        return create(h, new TeleOpLocalizer(pinpoint));
    }

    public static void setTeleOpAimOrigin(Pose pose) {
        teleOpAimOrigin = pose;
    }

    public static Pose consumeTeleOpAimOrigin() {
        Pose pose = teleOpAimOrigin;
        teleOpAimOrigin = null;
        return pose;
    }

    private static Follower create(HardwareMap h, Localizer localizer) {
        return new Follower(
                localizer,
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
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
            c.xPodOffset.set(-3.25492126);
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
                Controller primaryTranslationalForward = Controller.proportional(0.35977375487859564);
                Controller secondaryTranslationalForward = Controller.proportional(0.13292678909585948);
                Controller primaryTranslationalLateral = Controller.proportional(0.5053958341134418);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18673025627951462);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013129115150095724));
                c.brake.set(Controller.proportionalFeedforward(0.011159747877581365));

                c.headingFeedback.set(Controller.proportional(5.194227087458529));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05593931710451784, 0.0043337299526601215));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11752234648675332, 0.10636406494380565));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010654092614911853, 0.0010186749589178598));

                c.maxAchievableForwardVelocity.set(77.18957584498257);
                c.maxAchievableStrafeVelocity.set(63.92300127699502);
                c.naturalForwardDeceleration.set(27.59561749640595);
                c.naturalStrafeDeceleration.set(57.62581852223945);
            }
    );
}
