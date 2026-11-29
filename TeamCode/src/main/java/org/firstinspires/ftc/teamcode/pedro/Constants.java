package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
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
    public static final String DRIVER_TELEOP_NAME = "23382 Teleop";
    public static final String colorLeft = "BLUE";
    public static final String colorRight = "RED";
    public static String selectedTeam = "UNSELECTED";

    /** Blue side tracks the blue AprilTags (IDs 38-45); red side tracks the red tags (IDs 30-37). */
    public static boolean isBlue() {
        return colorLeft.equals(selectedTeam);
    }

    // ---- Turret aiming (field frame: Pedro, inches, origin at a field corner, 144 x 144) ----
    // goBILDA 5-turn servo = 1800 deg for 0..1 at 500-2500 us; it drives the SMALL gear of the
    // 2.75:1 turret, so the turret turns 1/2.75 as far as the servo.
    public static final double TURRET_SERVO_DEG_PER_UNIT = 1800.0;
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double TURRET_DEG_PER_UNIT = TURRET_SERVO_DEG_PER_UNIT / TURRET_GEAR_RATIO; // ~654.5
    public static final double TURRET_CENTER = 0.5;       // measured: turret points straight ahead
    public static final double TURRET_MIN = 0.386;        // measured safe limits
    public static final double TURRET_MAX = 0.624;
    /** +1 if a larger servo command swings the turret counter-clockwise (left); flip to -1 if not. */
    public static final double TURRET_SIGN = -1.0;

    // These offsets use the local PLAY frame (+x forward, +y left).
    // Start every match facing the alliance HIVE, then the goal is
    // straight ahead. MEASURE the distance from the robot's center to the HIVE's alliance-side
    // cell opening (inches) and set it here; set LEFT if you start off-axis (+ = left of heading).
    public static final double GOAL_FORWARD_IN = 48.0; // 4 ft from the start spot to the HIVE
    public static final double GOAL_HEIGHT_IN = 60.0;  // 5 ft; CELL opening is 53.5-65.6 in up
    // Start centered on the blue HIVE's line, so red's HIVE is 25.5 in (center to center) to the
    // robot's right when facing the HIVE. +y is left.
    public static double goalLeftIn() {
        if (isBlue()) {
            return 0.0;
        }
        return -25.5;
    }

    public static final double pollenWeight = 24.95; //weight in g
    public static final double pollenDiameter = 2.8; //length in cm
    public static final double nectarWeight = 41.28; //weight in g
    public static final double nectarDiameter = 3.6; //length in cm

    public static final String FRONT_LEFT_DRIVE_MOTOR_NAME = "frontleft";
    public static final String FRONT_RIGHT_DRIVE_MOTOR_NAME = "frontright";
    public static final String BACK_LEFT_DRIVE_MOTOR_NAME = "backleft";
    public static final String BACK_RIGHT_DRIVE_MOTOR_NAME = "backright";
    public static final String PINPOINT_NAME = "pinpoint";
    public static final String LIMELIGHT_NAME = "limelight";

    public static final String COLOR_LEFT_SENSOR_NAME = "colorLeft";
    public static final String COLOR_RIGHT_SENSOR_NAME = "colorRight";

    public static final String INTAKE_LEFT_MOTOR_NAME = "intakeLeft";
    public static final String INTAKE_RIGHT_MOTOR_NAME = "intakeRight";
    public static final String LOADER_LEFT_SERVO_NAME = "loaderLeft";
    public static final String LOADER_RIGHT_SERVO_NAME = "loaderRight";

    public static final String TURRET_FLYWHEEL_MOTOR_NAME = "turret";
    public static final String TURRET_LINKAGE_SERVO_NAME = "linkage";
    public static final String TURRET_ROTATION_SERVO_NAME = "turretServo";
    public static final String TURRET_BLOCKER_SERVO_NAME = "blocker";
    public static final String INTAKE_KICKERRIGHT_SERVO_NAME = "kickerRight";
    public static final String INTAKE_KICKERLEFT_SERVO_NAME = "kickerLeft";

    public static final int TURRET_FLYWHEEL_TICKS_PER_REVOLUTION = 28; // goBILDA 5203-2402-0001
    public static final double TURRET_FLYWHEEL_MAX_TEST_RPM = 5000.0;

    // Flywheel speed while the turret is activated. TODO tune: 3500 RPM is a placeholder.
    public static final double TURRET_FLYWHEEL_SHOT_RPM = 3500.0;
    public static final double TURRET_FLYWHEEL_SHOT_TICKS_PER_SEC =
            TURRET_FLYWHEEL_SHOT_RPM * TURRET_FLYWHEEL_TICKS_PER_REVOLUTION / 60.0;

    public static final double TURRET_FLYWHEEL_KP = 12.5;
    public static final double TURRET_FLYWHEEL_KI = 1;
    public static final double TURRET_FLYWHEEL_KD = 0.0;
    public static final double TURRET_FLYWHEEL_KF = 14.5;


    public static Follower create(HardwareMap h) {
        return create(h, localizerConfig);
    }

    public static Follower createForTeleOp(HardwareMap h) {
        return create(h, pinpointConfig(PinpointLocalizer.ResetMode.NONE));
    }

    private static Follower create(HardwareMap h, PinpointConfig config) {
        return new Follower(
                new PinpointLocalizer(h, config),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(Constants.FRONT_LEFT_DRIVE_MOTOR_NAME);
        c.frontRightName.set(Constants.FRONT_RIGHT_DRIVE_MOTOR_NAME);
        c.backLeftName.set(Constants.BACK_LEFT_DRIVE_MOTOR_NAME);
        c.backRightName.set(Constants.BACK_RIGHT_DRIVE_MOTOR_NAME);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = pinpointConfig(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);

    private static PinpointConfig pinpointConfig(PinpointLocalizer.ResetMode resetMode) {
        return new PinpointConfig(c -> {
            c.resetMode.set(resetMode);
            c.name.set(Constants.PINPOINT_NAME);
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
