package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {
    private DcMotor intakeLeft;
    private DcMotor intakeRight;
    private double currentPower = 0.0;
    private long lastUpdateTime = System.nanoTime();
    private CRServo kickerLeft;
    private CRServo kickerRight;
    private boolean kickersEnabled = false;

    /** Forward kicker power is only applied while enabled; reverse (outtake) always runs. */
    public void setKickersEnabled(boolean enabled) {
        kickersEnabled = enabled;
    }

    public void stop() {
        kickersEnabled = false;
        currentPower = 0;
        lastUpdateTime = System.nanoTime();
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        kickerLeft.setPower(0);
        kickerRight.setPower(0);
    }

    // Maximum power change per second
    private static final double RAMP_RATE = 6.5;

    public void init(HardwareMap hardwareMap){
        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        intakeLeft.setDirection(DcMotor.Direction.REVERSE);
        kickerLeft = hardwareMap.get(CRServo.class, "kickerLeft");
        kickerRight = hardwareMap.get(CRServo.class, "kickerRight");
        kickerLeft.setDirection(CRServo.Direction.REVERSE);
    }

    public void stop() {
        currentPower = 0;
        lastUpdateTime = System.nanoTime();
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        kickerLeft.setPower(0);
        kickerRight.setPower(0);
    }

    /**
     * Gradually adjusts both intake motors toward the target power.
     * Must be called repeatedly inside the op mode loop.
     *
     * @param targetPower Desired motor power from -1.0 to 1.0.
     */

    public void setPowerGradual(double targetPower) {
        targetPower = Math.max(-1.0, Math.min(1.0, targetPower));

        long now = System.nanoTime();
        double dt = (now - lastUpdateTime) / 1e9;
        lastUpdateTime = now;

        // Drop forward power immediately when outtake takes over.
        if (targetPower < 0 && currentPower > 0) {
            currentPower = 0;
        }

        double maxChange = RAMP_RATE * dt;
        double difference = targetPower - currentPower;

        if (Math.abs(difference) <= maxChange) {
            currentPower = targetPower;
        } else {
            currentPower += Math.copySign(maxChange, difference);
        }
        double kickerPower;

        if (kickersEnabled || targetPower < 0) {
            kickerPower = targetPower;
        } else {
            kickerPower = 0;
        }
        kickerLeft.setPower(kickerPower);
        kickerRight.setPower(kickerPower);
        intakeLeft.setPower(currentPower);
        intakeRight.setPower(currentPower);
    }


}
