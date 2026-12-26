package org.firstinspires.ftc.teamcode.pedro;

/** Diagnostic load estimate at 1400 TPS. Never commands motors or changes inventory. */
public final class IntakeCompression {
    private long start = -1, last = -1, window;
    private double totalA, totalSpeed, amps = Double.NaN, speed = Double.NaN;
    private int samples;
    private boolean detected, newWindow;

    public void update(long ms, boolean collecting, double target, double left, double right,
                       double current, long ageMs) {
        newWindow = false;
        if (!collecting || target != 1400 || ageMs < 0 || ageMs > 80 || !Double.isFinite(current)
                || left < 500 || right < 500 || (last >= 0 && ms - last > 120)) {
            start = last = -1;
            detected = false;
            amps = speed = Double.NaN;
            return;
        }
        last = ms;
        if (start < 0) {
            start = ms;
            window = ms + 250; // Ignore acceleration after reaching the pickup setpoint.
            samples = 0;
            totalA = totalSpeed = 0;
        }
        if (ms < window) return;
        totalA += current;
        totalSpeed += (left + right) / 2;
        samples++;
        if (ms - window < 300) return;
        amps = totalA / samples;
        speed = totalSpeed / samples;
        newWindow = true;
        // Provisional thresholds from empty and loaded pickup logs.
        detected = samples >= 4 && amps >= 2.15 && speed < 1360 && speed >= 800;
        totalA = totalSpeed = 0;
        samples = 0;
        window = ms;
    }

    public boolean newWindow() { return newWindow; }
    public boolean detected() { return detected; }
    public double amps() { return amps; }
    public double speed() { return speed; }
}
