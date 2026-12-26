package org.firstinspires.ftc.teamcode.pedro;

/** Display only. Never authorizes or delays a shot. */
public enum ShooterLight {
    OFF(0), RED(0.280), GREEN(0.500);

    public final double position;
    ShooterLight(double position) { this.position = position; }

    public static ShooterLight status(boolean shooting) {
        return shooting ? RED : GREEN;
    }
}
