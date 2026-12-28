package org.firstinspires.ftc.teamcode.pedro;

/** Pickup load estimate at 1400 TPS. Never commands motors or changes inventory. */
public final class IntakeCompression {
    /** Avoid comparing current and velocity across a battery sag. Thresholds
     * are provisional until paired voltage and pickup logs are available. */
    public static final class Battery {
        private static final long STABLE_MS = 300, MAX_AGE_MS = 250;
        private static final double MAX_CHANGE_V = 0.5;
        private long since = -1, last = -1;
        private double reference, volts = Double.NaN, minimum = Double.NaN;

        public void sample(long ms, double value) {
            if (!Double.isFinite(value) || value <= 0) {
                since = last = -1;
                volts = Double.NaN;
                return;
            }
            if (last < 0 || ms - last > MAX_AGE_MS || Math.abs(value - reference) >= MAX_CHANGE_V
                    || Math.abs(value - volts) >= MAX_CHANGE_V) {
                since = ms;
                reference = value;
            }
            volts = value;
            last = ms;
            minimum = Double.isNaN(minimum) ? value : Math.min(minimum, value);
        }

        public boolean stable(long ms) {
            return last >= 0 && ms >= last && ms - last <= MAX_AGE_MS && last - since >= STABLE_MS;
        }

        public double volts() { return volts; }
        public double minimum() { return minimum; }
    }

    private long start = -1, last = -1, window;
    private double totalA, totalSpeed, amps = Double.NaN, speed = Double.NaN;
    private int samples;
    private boolean detected, newWindow, measuringFourth, paused;

    public void update(long ms, boolean collecting, double target, double left, double right,
                       double current, long ageMs) {
        update(ms, collecting, target, left, right, current, ageMs, true, false);
    }

    public void update(long ms, boolean collecting, double target, double left, double right,
                       double current, long ageMs, boolean voltageStable, boolean threeHeld) {
        newWindow = false;
        if (!collecting || target != 1400 || ageMs < 0 || ageMs > 80 || !Double.isFinite(current)
                || !Double.isFinite(left + right) || left < 500 || right < 500
                || (last >= 0 && ms - last > 120)) {
            start = last = -1;
            detected = paused = false;
            amps = speed = Double.NaN;
            return;
        }
        last = ms;
        if (start < 0 || threeHeld != measuringFourth || paused || !voltageStable) {
            if (start < 0) start = ms;
            measuringFourth = threeHeld;
            window = Math.max(start + 250, ms);
            samples = 0;
            totalA = totalSpeed = 0;
            amps = speed = Double.NaN;
            detected = false;
        }
        paused = threeHeld && !voltageStable;
        if (!voltageStable) {
            // Exclude readings during a sag. Keep the original motor startup time
            // for the fourth ball so recovery doesn't incur a second spin-up delay.
            if (!threeHeld) start = -1;
            return;
        }
        if (ms < window) return;
        totalA += current;
        totalSpeed += (left + right) / 2;
        samples++;
        if (ms - window < (measuringFourth ? 150 : 300)) return;
        // A busy TeleOp loop can deliver only three readings in 150 ms.
        // Give the fourth reading time to arrive without accepting sparse data.
        if (measuringFourth && samples < 4 && ms - window < 250) return;
        amps = totalA / samples;
        speed = totalSpeed / samples;
        newWindow = true;
        // Provisional thresholds from empty and loaded pickup logs.
        detected = samples >= 4 && amps >= 2.15 && speed < 1360 && speed >= (measuringFourth ? 700 : 800);
        totalA = totalSpeed = 0;
        samples = 0;
        window = ms;
    }

    public boolean newWindow() { return newWindow; }
    public boolean paused() { return paused; }
    public boolean sampling() { return start >= 0; }
    public boolean detected() { return detected; }
    public double amps() { return amps; }
    public double speed() { return speed; }
}
