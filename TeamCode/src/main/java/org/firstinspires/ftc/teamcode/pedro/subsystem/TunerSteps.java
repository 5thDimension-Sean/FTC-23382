package org.firstinspires.ftc.teamcode.pedro.subsystem;

/** Release RB to rearm after completion or cancellation. */
final class TunerSteps {
    // Cumulative end times in milliseconds. Leave time for flywheel spin-down.
    static TunerSteps forMotor() {
        // Revisit 60% from above to compare against the rising step.
        return new TunerSteps(new double[]{0, 0.35, 0.60, 1, 0.60, 0},
                1000, 5000, 9000, 13000, 17000, 21000);
    }

    static TunerSteps forServo() {
        return new TunerSteps(new double[]{0, 15, -15, 60, -60, 0},
                1000, 2000, 3000, 4500, 6500, 8000);
    }

    private final double[] targets;
    private final int[] endsMs;

    private TunerSteps(double[] targets, int... endsMs) {
        if (targets.length != endsMs.length) throw new IllegalArgumentException("Missing step time");
        this.targets = targets;
        this.endsMs = endsMs;
    }
    private long started;
    private boolean running;
    private boolean locked;
    private int phase = -1;

    void reset() {
        running = locked = false;
        phase = -1;
    }

    int update(boolean rb, boolean a) {
        return update(rb, a, System.nanoTime());
    }

    int update(boolean rb, boolean a, long now) {
        if (!rb) {
            reset();
        } else if (!locked) {
            if (a && !running) {
                started = now;
                running = true;
            }
            if (running) {
                long elapsedMs = (now - started) / 1_000_000L;
                phase = 0;
                while (phase < endsMs.length && elapsedMs >= endsMs[phase]) phase++;
                if (!a || phase >= endsMs.length) {
                    locked = true;
                    running = false;
                    phase = -1;
                }
            }
        }
        return phase;
    }

    boolean locked() { return locked; }
    double target() { return targets[phase]; }

    String status() {
        if (locked) return "Release RB to rearm";
        return running ? "Step " + (phase + 1) + " / " + targets.length : "Ready";
    }
}
