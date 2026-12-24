package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Single chain servo on Control Hub port 5, calibrated with Chain Matchloader Tuner. */
public final class ChainMatchloader {
    private static final double START = 0.3480;
    private static final double DRIVE = 0.3430;
    private static final double DOWN = 0.2830;
    private ServoImplEx servo;
    private double command;

    public void init(HardwareMap map) {
        servo = map.get(ServoImplEx.class, "loaderLeft");
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        move(START);
    }

    public void stow() { move(START); }
    public void drive() { move(DRIVE); }
    public void down() {
        move(DOWN);
        servo.setPwmEnable();
    }

    public boolean pwmEnabled() { return servo.isPwmEnabled(); }
    public int port() { return servo.getPortNumber(); }
    public double position() { return command; }

    public void toggleDriveDown() {
        if (command < (DOWN + DRIVE) / 2) drive();
        else down();
    }

    public void adjustPosition(double delta) {
        move(Math.max(DOWN, Math.min(START, command + delta)));
    }

    private void move(double position) {
        servo.setPosition(position);
        command = position;
    }
}
