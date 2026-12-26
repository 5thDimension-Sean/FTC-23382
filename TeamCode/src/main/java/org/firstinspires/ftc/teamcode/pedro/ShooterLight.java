package org.firstinspires.ftc.teamcode.pedro;

/** Display only. Never authorizes or delays a shot. */
public enum ShooterLight {
    OFF(0), RED(0.280), ORANGE(0.333), YELLOW(0.388), GREEN(0.500), BLUE(0.611);

    public static ShooterLight inventory(int held) {
        if (held < 0) return OFF;
        if (held == 0) return RED;
        if (held == 1) return ORANGE;
        if (held == 2) return YELLOW;
        if (held == 3) return BLUE;
        return GREEN;
    }

    public final double position;
    ShooterLight(double position) { this.position = position; }

    public static ShooterLight status(boolean shooting) {
        return shooting ? RED : GREEN;
    }
}
