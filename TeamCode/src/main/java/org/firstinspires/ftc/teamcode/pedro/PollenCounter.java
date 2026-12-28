package org.firstinspires.ftc.teamcode.pedro;

/** Estimates inventory from distinct ramp obstructions and commanded roller direction. */
public final class PollenCounter {
    public enum Reading { UNKNOWN, CLEAR, BLOCKED }
    private static final long CLEAR_MS = 80;
    private static final long FAST_CLEAR_MS = 45;
    private static final long FOURTH_CLEAR_MS = 30;
    private boolean fourthGap, gapLoaded;
    private static final long MATCH_MS = 1500;
    private static final long OCCUPIED_MS = 500;
    private long occupiedSince = -1, lastSample = -1;
    private long clearSince = -1, firstOccupied = -1, lastSeen = -1;
    private boolean armed;
    private int arrivals, withSightings, estimate, firstDirection;
    private int firstWindows, fourthWindows, stackWindows;
    private long firstPickupMs = -1;
    private boolean rollingStack;
    private double stackAmps, stackSpeed;
    private int referenceWindows;
    private long pauseSince = -1;
    private long ignoreBeamUntil = -1;
    private boolean fromLoad;

    public static boolean candidate(int id, int yellowId, int width, int height) {
        int small = Math.min(width, height);
        return id == yellowId && small >= 8 && Math.max(width, height) <= 1.5 * small;
    }

    public void floor(int visible, long ms) {
        if (visible > 0) lastSeen = ms;
    }

    /** Hold the estimate during spin-up and between pulses. Reset when feed actually opens. */
    public static int teleOpDirection(boolean intake, boolean reverse, boolean blockerOpen, boolean shootingEnabled) {
        if (reverse || (intake && blockerOpen)) return -1;
        return intake && !shootingEnabled ? 1 : 0;
    }

    public void ramp(Reading reading, long ms, int direction) {
        ramp(reading, ms, direction, false);
    }

    // Instantaneous load corroborates short gaps. Continuous load is handled separately.
    public static boolean loaded(double target, double left, double right, double amps, long ageMs) {
        double speed = (left + right) / 2;
        return target == 1400 && ageMs >= 0 && ageMs <= 100 && amps >= 3.6
                && left > 0 && right > 0 && speed >= 800 && speed <= 1220;
    }

    public void ramp(Reading reading, long ms, int direction, boolean loaded) {
        ramp(reading, ms, direction, loaded, false);
    }

    public static boolean passing(double target, double left, double right, double amps, long ageMs) {
        double speed = (left + right) / 2;
        return target == 1400 && ageMs >= 0 && ageMs <= 60 && amps >= 2.7
                && left > 0 && right > 0 && speed >= 800 && speed <= 1300;
    }

    public void ramp(Reading reading, long ms, int direction, boolean loaded, boolean passing) {
        // Outtake and shot feed reset inventory even if no ball crosses D0.
        if (direction < 0) {
            resetLoad();
            rollingStack = false;
            firstPickupMs = -1;
            ignoreBeamUntil = -1;
            fromLoad = false;
            estimate = arrivals = withSightings = 0;
            occupiedSince = lastSample = clearSince = firstOccupied = lastSeen = -1;
            armed = fourthGap = gapLoaded = false;
            return;
        }
        if (lastSample >= 0 && ms - lastSample > 150) {
            occupiedSince = clearSince = -1;
            fourthGap = false;
        }
        boolean eligible = estimate == 3 && direction > 0 && reading != Reading.UNKNOWN;
        if (!eligible) fourthGap = false;
        if (reading == Reading.CLEAR && clearSince < 0) {
            // A load-confirmed fourth can briefly uncover the beam even when
            // motion keeps D0 from staying blocked for half a second.
            fourthGap = eligible && (sustainedOccupancy() || loaded);
            gapLoaded = false;
        }
        // Require load on both sides of a short gap, not every sample while
        // the stack shifts. A single clear sample cannot qualify.
        if (fourthGap && reading == Reading.CLEAR && loaded) gapLoaded = true;
        long previousSample = lastSample;
        lastSample = ms;
        boolean occupied = reading == Reading.BLOCKED;
        boolean middle = estimate == 1 || estimate == 2;
        boolean wasClear = clearSince >= 0;
        // Only accept a short gap after at least two clear samples.
        if (middle && occupied && clearSince >= 0 && previousSample > clearSince
                && ms - clearSince >= FAST_CLEAR_MS && direction > 0) armed = true;
        if (occupied) {
            if (occupiedSince < 0) occupiedSince = ms;
        } else {
            occupiedSince = -1;
        }
        if (reading == Reading.CLEAR) {
            if (clearSince < 0) clearSince = ms;
            if (ms - clearSince >= CLEAR_MS) armed = true;
        } else {
            if (clearSince >= 0 && (previousSample == clearSince || ms - clearSince < FOURTH_CLEAR_MS
                    || !gapLoaded)) fourthGap = false;
            clearSince = -1;
        }
        if ((!armed && !(fourthGap && loaded)) || !occupied) {
            firstOccupied = -1;
            return;
        }
        boolean quickPass = middle && wasClear && passing && direction > 0 && firstOccupied < 0
                && previousSample >= 0 && ms - previousSample <= 60;
        if (firstOccupied < 0 || ms - firstOccupied > 100) {
            firstOccupied = ms;
            firstDirection = direction;
            if (!quickPass) return;
        }
        // Consume each obstruction once, including idle events. A held ball
        // must not become a new pickup when the intake is switched on.
        // Once rapid pickups compress together, the same balls can repeatedly
        // clear and re-block D0. Keep logging those events without adding balls.
        if (direction > 0 && direction == firstDirection && estimate < 4 && !rollingStack
                && firstOccupied >= ignoreBeamUntil) {
            estimate++;
            if (estimate == 1) firstPickupMs = ms;
            fromLoad = false;
            resetLoad();
        }
        arrivals++;
        if (lastSeen >= 0 && ms >= lastSeen && ms - lastSeen <= MATCH_MS) withSightings++;
        armed = false;
        fourthGap = false;
        firstOccupied = -1;
    }

    private void resetLoad() {
        firstWindows = fourthWindows = stackWindows = 0;
        pauseSince = -1;
        referenceWindows = 0;
        stackAmps = stackSpeed = 0;
    }

    /** Call once after the last ramp sample in each loop. */
    public void observeCompression(IntakeCompression load, Reading reading) {
        if (estimate == 3 && firstPickupMs >= 0 && lastSample - firstPickupMs < 1000) {
            rollingStack = true;
        }
        if (reading == Reading.UNKNOWN || !load.sampling()) {
            resetLoad();
            return;
        }
        if (estimate == 3) {
            observeFourth(load);
            return;
        }
        if (!load.detected()) {
            resetLoad();
            return;
        }
        if (reading != Reading.CLEAR) firstWindows = 0;
        if (!load.newWindow()) return;
        // Rapid entry may give just one continuous obstruction for three balls.
        // Require two consecutive loaded windows after half a second on D0.
        if ((estimate == 1 || estimate == 2) && sustainedOccupancy()
                && load.amps() >= 3.6 && load.speed() <= 1180) {
            if (++stackWindows >= 2) {
                rollingStack = true;
                estimate = 3;
                fromLoad = true;
                stackAmps = load.amps();
                stackSpeed = load.speed();
                referenceWindows = 1;
            }
            return;
        }
        stackWindows = 0;
        if (estimate == 0 && armed && reading == Reading.CLEAR) {
            if (++firstWindows >= 3) {
                estimate = 1;
                firstPickupMs = lastSample;
                fromLoad = true;
                ignoreBeamUntil = lastSample + 500; // Suppress a late crossing by the same ball.
            }
        }
    }

    private void observeFourth(IntakeCompression load) {
        // Never confirm through a voltage change. A short pause can keep the
        // three-ball reference, but both confirmation windows must be fresh.
        if (load.paused()) {
            if (pauseSince < 0) pauseSince = lastSample;
            if (lastSample - pauseSince >= 600) resetLoad();
            fourthWindows = 0;
            return;
        }
        if (pauseSince >= 0 && lastSample - pauseSince >= 600) resetLoad();
        pauseSince = -1;
        if (!load.newWindow()) return;
        if (!load.detected() || load.amps() < 3.0) {
            resetLoad();
            return;
        }
        // Establish the stack first. A sideways fourth ball can briefly clear
        // D0, so it shouldn't force another 500 ms wait after that.
        if (referenceWindows < 2 && !rollingStack && !sustainedOccupancy()) return;
        double amps = load.amps(), speed = load.speed();
        // Learn the actual three-ball load, including tightly compressed stacks.
        // Establish the reference in one window. The next confirmed rise is
        // sufficient, so a moving driver gets a useful light promptly.
        if (referenceWindows == 0 || (referenceWindows == 1
                && (Math.abs(amps - stackAmps) > 0.45 || Math.abs(speed - stackSpeed) > 55))) {
            stackAmps = amps;
            stackSpeed = speed;
            referenceWindows = 1;
            return;
        }
        double rise = amps - stackAmps, drop = stackSpeed - speed;
        if (referenceWindows >= 2 && rise >= Math.max(0.6, stackAmps * 0.15)
                && drop >= 65 && amps >= 4.0) {
            estimate = 4;
            fromLoad = true;
            return;
        }
        fourthWindows = 0;
        // Follow slow drift without folding the start of a new pickup into the reference.
        if (referenceWindows == 1 || (rise < 0.4 && drop < 45)) {
            double fraction = referenceWindows == 1 ? 0.5 : 0.15;
            stackAmps += fraction * rise;
            stackSpeed -= fraction * drop;
            referenceWindows = 2;
        }
    }

    public double referenceAmps() { return referenceWindows == 2 ? stackAmps : Double.NaN; }
    public double referenceSpeed() { return referenceWindows == 2 ? stackSpeed : Double.NaN; }
    public boolean fromLoad() { return fromLoad; }

    public boolean sustainedOccupancy() {
        return occupiedSince >= 0 && lastSample - occupiedSince >= OCCUPIED_MS;
    }

    public int estimate() { return estimate; }
    public boolean armed() { return armed; }
    public int arrivals() { return arrivals; }
    public int withSightings() { return withSightings; }
}
