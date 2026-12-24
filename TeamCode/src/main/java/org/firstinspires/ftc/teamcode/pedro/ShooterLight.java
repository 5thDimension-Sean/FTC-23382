package org.firstinspires.ftc.teamcode.pedro;

/** Display only. Never authorizes or delays a shot. */
public enum ShooterLight {
    OFF(0), RED(0.280), YELLOW(0.388), GREEN(0.500);

    public final double position;
    ShooterLight(double position) { this.position = position; }

    public static final double CENTER_TOLERANCE_DEG = 3.0;

    public static ShooterLight status(boolean requested, boolean feeding,
                                      double aimErrorDegrees, boolean ready) {
        if (!requested) return GREEN;
        if (feeding) return RED;
        if (!Double.isFinite(aimErrorDegrees)) return OFF;
        if (Math.abs(aimErrorDegrees) > CENTER_TOLERANCE_DEG) return YELLOW;
        return ready ? GREEN : OFF;
    }
}
