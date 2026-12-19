package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

public class loader {
    private static final double STOWED_POSITION = 0.4985;
    private static final double DRIVE_POSITION = 0.4685;
    private static final double DOWN_POSITION = 0.325;

    public ServoImplEx loaderLeft;
    public ServoImplEx loaderRight;

    public void init(HardwareMap hardwareMap) {
        loaderLeft = hardwareMap.get(ServoImplEx.class, "loaderLeft");
        loaderRight = hardwareMap.get(ServoImplEx.class, "loaderRight");
        loaderLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        loaderRight.setPwmRange(new PwmControl.PwmRange(500, 2500));
        position("stowed");
    }

    /**
     * Moves both loader servos to a predefined position.
     *
     * @param position "stowed" for INIT, "drive" or "up" for travel, "down" for loading.
     */
    public void position(String position) {
        if (position.equalsIgnoreCase("stowed")) {
            setMirroredPosition(STOWED_POSITION);
        } else if (position.equalsIgnoreCase("drive") || position.equalsIgnoreCase("up")
                || position.equalsIgnoreCase("open")) {
            setMirroredPosition(DRIVE_POSITION);
        } else if (position.equalsIgnoreCase("down") || position.equalsIgnoreCase("close")) {
            setMirroredPosition(DOWN_POSITION);
        }
    }

    public void adjustPosition(double delta) {
        setMirroredPosition(Range.clip(loaderLeft.getPosition() + delta, DOWN_POSITION, STOWED_POSITION));
    }

    public void toggleDriveDown() {
        position(loaderLeft.getPosition() < (DOWN_POSITION + DRIVE_POSITION) / 2 ? "drive" : "down");
    }

    private void setMirroredPosition(double leftPosition) {
        loaderLeft.setPosition(leftPosition);
        loaderRight.setPosition(1 - leftPosition);
    }
    /**
     * Incrementally adjusts both loader servos by 0.01 per call.
     *
     * @param direction 0 to lower the loader, 1 to raise it.
     */
    public void positionManual(int direction) {
        if (direction == 0 || direction == 1) {
            double step = direction == 0 ? -0.01 : 0.01;
            setMirroredPosition(Range.clip(loaderLeft.getPosition() + step, 0, 1));
        }
    }


}
