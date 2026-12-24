package org.firstinspires.ftc.teamcode.pedro.subsystem;

/** Degrees at the ring. The servo handles its own shaft position loop. */
public final class AxonPositionController {
    public static final double RATE_DEG_S = 180;
    // Unity position feedforward. External corrections need an independent ring angle.
    public static final double KP = 0, KI = 0, KD = 0, KF = 1;
    private final double kp, ki, kd, kf;
    private double reference, integral, lastMeasurement;
    private boolean hadMeasurement;

    public AxonPositionController(double initialDegrees) {
        this(initialDegrees, KP, KI, KD, KF);
    }

    public AxonPositionController(double initialDegrees, double p, double i, double d, double f) {
        reference = initialDegrees;
        kp = p;
        ki = i;
        kd = d;
        kf = f;
    }

    public double update(double target, double dt, double measuredDegrees) {
        dt = Math.max(0, Math.min(dt, 0.05));
        reference += limit(target - reference, RATE_DEG_S * dt);
        double command = kf * reference;
        if (!Double.isFinite(measuredDegrees)) {
            hadMeasurement = false;
            integral = 0;
            return command;
        }
        double error = reference - measuredDegrees;
        double velocity = hadMeasurement && dt > 0 ? (measuredDegrees - lastMeasurement) / dt : 0;
        lastMeasurement = measuredDegrees;
        hadMeasurement = true;
        integral = limit(integral + ki * error * dt, 2);
        return command + limit(kp * error + integral - kd * velocity, 5);
    }

    private static double limit(double value, double bound) {
        return Math.max(-bound, Math.min(value, bound));
    }
}
