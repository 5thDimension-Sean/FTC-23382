package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeUnit;

public class intake {
    private static final double MAX_MOTOR_POWER = 0.75;
    // Shared axle sustained 2320 ticks/s at full power. Reserve headroom for load.
    static final double TELEOP_TARGET_TPS = 2000.0;
    public static final double RAPID_FEED_TPS = TELEOP_TARGET_TPS * .50;
    private static final double VELOCITY_F = 14.12;
    // Compression trial: correct light-load overspeed and loaded droop on both motors.
    private static final double VELOCITY_P = 4.0;
    private static final double FORWARD_RAMP_SEC = 0.50;
    private static final double STOP_RAMP_SEC = 0.25;
    private static final double REVERSE_RAMP_SEC = 0.25;
    private static final long CURRENT_SAMPLE_NS = TimeUnit.MILLISECONDS.toNanos(50);

    private DcMotorEx intakeLeft;
    private DcMotorEx intakeRight;
    private boolean teleOpPidf;
    private boolean velocityMode;
    private double targetTps;
    private long nextVelocitySample;
    private double leftTps, rightTps;
    // Forward TeleOp uses a fraction of TELEOP_TARGET_TPS. Other modes use motor power.
    private double currentPower = 0.0;
    private double requestedForward = 1.0;
    private long lastUpdateTime = System.nanoTime();
    private long nextCurrentSampleAt;
    private long currentSampleAt;
    private double leftCurrentAmps = Double.NaN;
    private double rightCurrentAmps = Double.NaN;

    public void stop() {
        currentSampleAt = nextCurrentSampleAt = 0;
        leftCurrentAmps = rightCurrentAmps = Double.NaN;
        currentPower = 0;
        requestedForward = 1.0;
        targetTps = 0;
        lastUpdateTime = System.nanoTime();
        if (intakeLeft != null) {
            intakeLeft.setPower(0);
        }
        if (intakeRight != null) {
            intakeRight.setPower(0);
        }
    }

    // Maximum power change per second
    private static final double RAMP_RATE = 6.5;

    public void init(HardwareMap hardwareMap) {
        intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        intakeLeft.setDirection(DcMotor.Direction.REVERSE);
        intakeRight.setDirection(DcMotor.Direction.FORWARD);
        teleOpPidf = false;
        stop();
        setVelocityMode(false);
    }

    public void initTeleOp(HardwareMap hardwareMap) {
        init(hardwareMap);
        intakeLeft.setVelocityPIDFCoefficients(VELOCITY_P, 0, 0, VELOCITY_F);
        intakeRight.setVelocityPIDFCoefficients(VELOCITY_P, 0, 0, VELOCITY_F);
        RobotLog.ii("IntakePIDF", "both P=%.2f I=0 D=0 F=%.2f target=%.0f",
                VELOCITY_P, VELOCITY_F, TELEOP_TARGET_TPS);
        teleOpPidf = true;
        setVelocityMode(true);
    }

    private void setVelocityMode(boolean enabled) {
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        DcMotor.RunMode mode = enabled ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        intakeLeft.setMode(mode);
        intakeRight.setMode(mode);
        velocityMode = enabled;
    }

    public double targetTicksPerSecond() {
        return targetTps;
    }

    public double leftTicksPerSecond() {
        return leftTps;
    }

    public double rightTicksPerSecond() {
        return rightTps;
    }

    public void sampleVelocity(long now) {
        if (now < nextVelocitySample) return;
        sampleVelocityNow(now);
    }

    public void sampleVelocityNow(long now) {
        nextVelocitySample = now + TimeUnit.MILLISECONDS.toNanos(100);
        leftTps = intakeLeft.getVelocity();
        rightTps = intakeRight.getVelocity();
    }

    /** Read load for stack detection and telemetry only. Never change motor direction. */
    public void sampleForwardCurrent(long now) {
        if (currentPower < Math.min(0.8, requestedForward) || now < nextCurrentSampleAt) return;
        nextCurrentSampleAt = now + CURRENT_SAMPLE_NS;
        readCurrent();
    }

    /** Paired speed and load readings for the pickup counter and its diagnostic. */
    public void samplePickup(long now, boolean forward) {
        if (now < nextCurrentSampleAt) return;
        nextCurrentSampleAt = now + TimeUnit.MILLISECONDS.toNanos(20);
        sampleVelocityNow(now);
        if (forward) readCurrent();
    }

    private void readCurrent() {
        leftCurrentAmps = intakeLeft.getCurrent(CurrentUnit.AMPS);
        rightCurrentAmps = intakeRight.getCurrent(CurrentUnit.AMPS);
        currentSampleAt = System.nanoTime();
    }

    /** Age of the paired forward-current readings, or -1 before the first sample. */
    public long currentSampleAgeMs() {
        return currentSampleAt == 0 ? -1 : TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - currentSampleAt);
    }

    public double leftCurrentAmps() {
        return leftCurrentAmps;
    }

    public double rightCurrentAmps() {
        return rightCurrentAmps;
    }

    /**
     * Gradually adjusts both intake motors toward the target power.
     * Must be called repeatedly inside the op mode loop.
     *
     * @param targetPower Desired motor power from -1.0 to 1.0.
     */

    public void setPowerGradual(double targetPower) {
        rampTo(Math.max(-MAX_MOTOR_POWER, Math.min(MAX_MOTOR_POWER, targetPower)));
    }

    public void runTeleOp(boolean forward, boolean reversing) {
        rampTo(reversing ? -MAX_MOTOR_POWER : forward ? 1.0 : 0);
    }

    public int competitionFeedTps(boolean reducedFeed) {
        return reducedFeed ? 1300 : 1400;
    }

    // Keep existing three-argument callers at their selected competition speed.
    public void runCompetitionFeed(boolean forward, boolean reversing, boolean reducedFeed) {
        runCompetitionFeed(forward, reversing, reducedFeed, false);
    }

    // Both motors drive the same intake/transfer axle.
    public void runCompetitionFeed(boolean forward, boolean reversing, boolean reducedFeed, boolean rapidFeed) {
        double speed = (rapidFeed ? RAPID_FEED_TPS : competitionFeedTps(reducedFeed)) / TELEOP_TARGET_TPS;
        rampTo(reversing ? -MAX_MOTOR_POWER : forward ? speed : 0);
    }

    public void holdStack() {
        rampTo(0.80);
    }

    double runOpenLoopTest(double elapsedSeconds) {
        if (teleOpPidf) throw new IllegalStateException("Use open-loop initialization");
        rampTo(Math.min(1.0, elapsedSeconds / 0.5));
        return currentPower;
    }

    // Preserve the open-loop pickup power used to measure the flower load
    // thresholds. Switch back to encoder control for the rapid transfer.
    public void runNectarPickup() {
        rampTo(MAX_MOTOR_POWER, false);
    }

    private void rampTo(double motorTargetPower) {
        rampTo(motorTargetPower, teleOpPidf);
    }

    private void rampTo(double motorTargetPower, boolean usePidf) {
        requestedForward = motorTargetPower > 0 ? motorTargetPower : 1.0;
        long now = System.nanoTime();
        double dt = (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        double maxChange = RAMP_RATE * dt;
        if (usePidf) {
            // Never skip the ramp after an idle period or a delayed control loop.
            dt = Math.min(dt, 0.04);
            if (motorTargetPower * currentPower < 0) motorTargetPower = 0;
            if (motorTargetPower > 0) maxChange = dt / FORWARD_RAMP_SEC;
            else if (motorTargetPower < 0) maxChange = MAX_MOTOR_POWER * dt / REVERSE_RAMP_SEC;
            else maxChange = (currentPower < 0 ? MAX_MOTOR_POWER : 1.0) * dt / STOP_RAMP_SEC;
        }

        double difference = motorTargetPower - currentPower;

        if (Math.abs(difference) <= maxChange) {
            currentPower = motorTargetPower;
        } else {
            currentPower += Math.copySign(maxChange, difference);
        }
        // Keep manual reverse power-controlled, including their ramp back to zero.
        boolean useVelocity = usePidf && currentPower >= 0;
        if (useVelocity != velocityMode) setVelocityMode(useVelocity);
        targetTps = useVelocity ? currentPower * TELEOP_TARGET_TPS : 0;
        if (useVelocity) {
            intakeLeft.setVelocity(targetTps);
            intakeRight.setVelocity(targetTps);
        } else {
            intakeLeft.setPower(currentPower);
            intakeRight.setPower(currentPower);
        }
    }


}
