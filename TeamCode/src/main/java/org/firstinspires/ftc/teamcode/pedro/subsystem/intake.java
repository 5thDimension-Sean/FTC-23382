package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeUnit;

public class intake {
    private static final double MAX_MOTOR_POWER = 0.75;
    private static final double JAM_CURRENT_AMPS = 3.5;
    private static final long JAM_SAMPLE_NS = TimeUnit.MILLISECONDS.toNanos(50);
    private static final long JAM_CONFIRM_NS = TimeUnit.MILLISECONDS.toNanos(180);
    private static final long JAM_REVERSE_NS = TimeUnit.MILLISECONDS.toNanos(250);
    private static final long JAM_REARM_NS = TimeUnit.MILLISECONDS.toNanos(400);

    private DcMotor intakeLeft;
    private DcMotor intakeRight;
    private double currentPower = 0.0;
    private long lastUpdateTime = System.nanoTime();
    private CRServo servoFeeder;
    private long nextJamSampleAt;
    private long overCurrentSince;
    private long jamReverseUntil;
    private double leftCurrentAmps = Double.NaN;
    private double rightCurrentAmps = Double.NaN;

    public void setFeederPower(double power) {
        servoFeeder.setPower(power);
    }

    public void stop() {
        jamReverseUntil = 0;
        overCurrentSince = 0;
        currentPower = 0;
        lastUpdateTime = System.nanoTime();
        if (servoFeeder != null) {
            setFeederPower(0);
        }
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
        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        intakeLeft.setDirection(DcMotor.Direction.REVERSE);
        servoFeeder = hardwareMap.get(CRServo.class, "servoFeeder");
        setFeederPower(0);
    }

    /** Returns whether TeleOp should briefly reverse the feed path while forward intake is requested. */
    public boolean reverseForJam(boolean intakeRequested) {
        long now = System.nanoTime();
        if (!intakeRequested) {
            jamReverseUntil = 0;
            overCurrentSince = 0;
            return false;
        }
        if (jamReverseUntil != 0) {
            if (now - jamReverseUntil < 0) {
                return true;
            }
            jamReverseUntil = 0;
            nextJamSampleAt = now + JAM_REARM_NS;
        }
        // Ignore the motor ramp and sample I2C current less often than the drive loop.
        if (currentPower < 0.8 * MAX_MOTOR_POWER || now - nextJamSampleAt < 0) {
            return false;
        }

        nextJamSampleAt = now + JAM_SAMPLE_NS;
        leftCurrentAmps = motorCurrent(intakeLeft);
        rightCurrentAmps = motorCurrent(intakeRight);
        if (!(leftCurrentAmps >= JAM_CURRENT_AMPS || rightCurrentAmps >= JAM_CURRENT_AMPS)) {
            overCurrentSince = 0;
            return false;
        }
        if (overCurrentSince == 0) {
            overCurrentSince = now;
        } else if (now - overCurrentSince >= JAM_CONFIRM_NS) {
            jamReverseUntil = now + JAM_REVERSE_NS;
            overCurrentSince = 0;
            return true;
        }
        return false;
    }

    private static double motorCurrent(DcMotor motor) {
        return motor instanceof DcMotorEx
                ? ((DcMotorEx) motor).getCurrent(CurrentUnit.AMPS)
                : Double.NaN;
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
        double motorTargetPower = Math.max(-MAX_MOTOR_POWER, Math.min(MAX_MOTOR_POWER, targetPower));

        long now = System.nanoTime();
        double dt = (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        // Drop forward power immediately when outtake takes over.
        if (motorTargetPower < 0 && currentPower > 0) {
            currentPower = 0;
        }

        double maxChange = RAMP_RATE * dt;
        double difference = motorTargetPower - currentPower;

        if (Math.abs(difference) <= maxChange) {
            currentPower = motorTargetPower;
        } else {
            currentPower += Math.copySign(maxChange, difference);
        }
        intakeLeft.setPower(currentPower);
        intakeRight.setPower(currentPower);
    }


}
