package org.firstinspires.ftc.teamcode.pedro;

/** D0 counts arrivals on the ramp. D2 counts completed passes and senses a held fourth ball. */
public final class PollenCounter {
    public enum Reading { UNKNOWN, CLEAR, BLOCKED }
    private static final long CLEAR_MS = 80, FAST_CLEAR_MS = 45;
    private static final long MATCH_MS = 1500, OCCUPIED_MS = 500;
    private static final long D2_PASS_MS = 25, D2_FULL_MS = 45, BOTH_HELD_MS = 200;
    // Clean D2 passes in the driving logs spanned at least 87 ms of blocked samples.
    private static final long D2_STRONG_PASS_MS = 70;
    private long occupiedSince = -1, lastSample = -1;
    private long clearSince = -1, firstOccupied = -1, lastSeen = -1;
    private boolean armed;
    private int arrivals, withSightings, rampCount, firstDirection;
    private int firstWindows, stackWindows;
    private long ignoreBeamUntil = -1;
    private boolean fromLoad;

    private int intakePasses;
    private long intakeClearSince = -1, intakeBlockedSince = -1;
    private enum Pass { NONE, PENDING, COUNTED }
    private Pass pass = Pass.NONE;
    private boolean intakeArmed, threeAtEntry, full;
    private boolean separateFromFirst, secondConfirmed;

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

    public static boolean passing(double target, double left, double right, double amps, long ageMs) {
        double speed = (left + right) / 2;
        return target == 1400 && ageMs >= 0 && ageMs <= 60 && amps >= 2.7
                && left > 0 && right > 0 && speed >= 800 && speed <= 1300;
    }

    public void sample(Reading ramp, Reading intake, long ms, int direction, boolean passing) {
        if (direction < 0) {
            // Outtake and actual shot feed take priority, even if both beams are covered.
            resetIntakePulse();
            full = armed = intakeArmed = fromLoad = secondConfirmed = false;
            rampCount = intakePasses = arrivals = withSightings = firstWindows = stackWindows = 0;
            occupiedSince = lastSample = clearSince = firstOccupied = lastSeen = ignoreBeamUntil = -1;
            return;
        }
        if (lastSample >= 0 && ms - lastSample > 150) {
            occupiedSince = clearSince = firstOccupied = -1;
            resetIntakePulse();
        }
        // Check D2 first so a third ball arriving at D0 in this sample cannot
        // also qualify as a new fourth ball.
        observeIntake(intake, ramp, ms, direction);
        observeRamp(ramp, ms, direction, passing);
        lastSample = ms;
    }

    private void resetIntakePulse() {
        // After a delayed or failed read, require a fresh timed obstruction.
        // A consumed pass needs a fresh clear before another ball can count.
        if (pass == Pass.COUNTED) intakeArmed = false;
        intakeClearSince = intakeBlockedSince = -1;
        pass = Pass.NONE;
        separateFromFirst = threeAtEntry = false;
    }

    private void completePass() {
        if (pass != Pass.PENDING) return;
        if (intakePasses < 3) intakePasses++;
        if (separateFromFirst) secondConfirmed = true;
        pass = Pass.COUNTED;
    }

    private void observeIntake(Reading intake, Reading ramp, long ms, int direction) {
        if (full) return; // A rolling ball can uncover D2. Hold green until feed or reverse.
        if (intake == Reading.UNKNOWN || (direction == 0 && intake == Reading.BLOCKED)) {
            if (direction == 0) intakeArmed = false;
            resetIntakePulse();
            return;
        }
        if (intake == Reading.CLEAR) {
            // A well-sampled pass can show violet or orange on the first clear.
            // Keep it consumed until a real gap so a bouncing ball counts once.
            if (direction == 0 && pass == Pass.PENDING) pass = Pass.NONE;
            if (intakePasses < 2 && intakeBlockedSince >= 0
                    && lastSample - intakeBlockedSince >= D2_STRONG_PASS_MS) completePass();
            intakeBlockedSince = -1;
            if (intakeClearSince < 0) intakeClearSince = ms;
            if (ms - intakeClearSince >= FAST_CLEAR_MS) {
                completePass();
                pass = Pass.NONE;
                intakeArmed = true;
            }
            return;
        }
        // A busy loop may sample the clear gap just once. A fresh D0 crossing
        // as D2 re-blocks corroborates two closely spaced pickups.
        if (pass == Pass.COUNTED && estimate() < 3 && intakeClearSince >= 0
                && ms - intakeClearSince >= FAST_CLEAR_MS && clearSince >= 0
                && ramp == Reading.BLOCKED) pass = Pass.NONE;
        intakeClearSince = -1;
        if (!intakeArmed) return; // Ignore a stuck-high input or a ball exiting after reset.
        if (intakeBlockedSince < 0) {
            intakeBlockedSince = ms;
            if (pass == Pass.NONE) {
                threeAtEntry = estimate() == 3;
                // D0 may have counted the first ball before D2 was armed.
                // Only pair it with a later pass after the ramp cleared.
                separateFromFirst = rampCount == 1 && !fromLoad && intakePasses == 0
                        && ramp == Reading.CLEAR && clearSince >= 0 && ms - clearSince >= CLEAR_MS;
            }
        }
        long held = ms - intakeBlockedSince;
        if (held >= D2_PASS_MS && pass == Pass.NONE) pass = Pass.PENDING;
        // Fast path for a new obstruction after blue. If rapid intake hid
        // earlier passes, require sustained occupancy at both physical positions.
        boolean bothHeld = ramp == Reading.BLOCKED && occupiedSince >= 0
                && ms - occupiedSince >= BOTH_HELD_MS && held >= BOTH_HELD_MS;
        if ((threeAtEntry && held >= D2_FULL_MS) || bothHeld) {
            full = true;
        }
    }

    private void observeRamp(Reading reading, long ms, int direction, boolean passing) {
        boolean occupied = reading == Reading.BLOCKED;
        boolean middle = rampCount == 1 || rampCount == 2;
        boolean wasClear = clearSince >= 0;
        if (middle && occupied && clearSince >= 0 && lastSample > clearSince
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
            clearSince = -1;
        }
        if (!armed || !occupied) {
            firstOccupied = -1;
            return;
        }
        boolean quickPass = middle && wasClear && passing && direction > 0 && firstOccupied < 0
                && lastSample >= 0 && ms - lastSample <= 60;
        if (firstOccupied < 0 || ms - firstOccupied > 100) {
            firstOccupied = ms;
            firstDirection = direction;
            if (!quickPass) return;
        }
        // Log each D0 crossing, but only D2 can confirm a fourth ball.
        if (direction > 0 && direction == firstDirection && rampCount < 3
                && firstOccupied >= ignoreBeamUntil) {
            rampCount++;
            fromLoad = false;
            firstWindows = stackWindows = 0;
        }
        arrivals++;
        if (lastSeen >= 0 && ms >= lastSeen && ms - lastSeen <= MATCH_MS) withSightings++;
        armed = false;
        firstOccupied = -1;
    }

    /** Compression can recover missed ramp events through three balls only. */
    public void observeCompression(IntakeCompression load, Reading reading) {
        if (estimate() >= 3 || reading == Reading.UNKNOWN || !load.sampling() || !load.detected()) {
            firstWindows = stackWindows = 0;
            return;
        }
        if (reading != Reading.CLEAR) firstWindows = 0;
        if (!load.newWindow()) return;
        // Rapid entry may give just one continuous obstruction for three balls.
        if ((rampCount == 1 || rampCount == 2) && sustainedOccupancy()
                && load.amps() >= 3.6 && load.speed() <= 1180) {
            if (++stackWindows >= 2) {
                rampCount = 3;
                fromLoad = true;
            }
            return;
        }
        stackWindows = 0;
        if (rampCount == 0 && armed && reading == Reading.CLEAR) {
            if (++firstWindows >= 3) {
                rampCount = 1;
                fromLoad = true;
                ignoreBeamUntil = lastSample + 500; // Suppress a late crossing by the same ball.
            }
        }
    }

    public boolean fromLoad() { return !full && fromLoad && rampCount > beamCount(); }
    public boolean sustainedOccupancy() {
        return occupiedSince >= 0 && lastSample - occupiedSince >= OCCUPIED_MS;
    }

    // A single ball can trigger both beams. Never add the two counts together.
    private int beamCount() { return secondConfirmed ? Math.max(2, intakePasses) : intakePasses; }
    public int estimate() { return full ? 4 : Math.max(rampCount, beamCount()); }
    public int intakePasses() { return intakePasses; }
    public int rampCount() { return rampCount; }
    public boolean armed() { return armed; }
    public int arrivals() { return arrivals; }
    public int withSightings() { return withSightings; }
}
