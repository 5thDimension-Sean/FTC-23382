package org.firstinspires.ftc.teamcode.pedro.subsystem;

/** Ring angles in degrees from straight ahead, positive to the left. */
public final class TurretTravel {
    public static final double LIMIT = 190.0;
    // Measured servo commands. Clockwise travel has a separate rear segment.
    public static final double LEFT_90 = 0.274;
    public static final double CENTER = 0.500;
    public static final double RIGHT_90 = 0.732;
    public static final double RIGHT_180 = 0.942;

    private TurretTravel() {}

    public static double servoPosition(double degrees) {
        double angle = Math.max(-LIMIT, Math.min(LIMIT, degrees));
        // Extend the last measured slope through the 10-degree rear overlap.
        if (angle < -90) {
            return RIGHT_90 + (-angle - 90) * (RIGHT_180 - RIGHT_90) / 90.0;
        }
        double span = angle >= 0 ? CENTER - LEFT_90 : RIGHT_90 - CENTER;
        return CENTER - angle * span / 90.0;
    }

    public static double angleDegrees(double position) {
        if (position > RIGHT_90) {
            return -90 - (position - RIGHT_90) * 90.0 / (RIGHT_180 - RIGHT_90);
        }
        double span = position <= CENTER ? CENTER - LEFT_90 : RIGHT_90 - CENTER;
        return (CENTER - position) * 90.0 / span;
    }

    public static double nearest(double requested, double previous) {
        double primary = Math.IEEEremainder(requested, 360.0);
        // In the rear overlap, both directions reach the same bearing.
        double alternate = primary < 0 ? primary + 360 : primary - 360;
        if (Math.abs(alternate) <= LIMIT
                && Math.abs(alternate - previous) < Math.abs(primary - previous)) {
            return alternate;
        }
        return primary;
    }
}
