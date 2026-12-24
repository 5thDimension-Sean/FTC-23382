package org.firstinspires.ftc.teamcode.pedro.deprecated.competition1;

/** Hardware-free checks of the competition blocker cadence. */
public final class CheckPairedFeed {
    public static void main(String[] args) {
        for (int window : new int[]{2000, 3000}) {
            for (int step : new int[]{1, 20, 37}) {
                PairedFeed feed = new PairedFeed();
                int count = 0;
                for (int t = 0; t < window; t += step) {
                    boolean old = feed.open();
                    boolean open = feed.updateWindow(t, window - t, true, true);
                    if (open && !old) count++;
                    if (step == 1) {
                        int phase = t % 960;
                        boolean expected = t < (window / 1000) * 960
                                && (phase < 220 || (phase >= 340 && phase < 560));
                        if (open != expected) throw new AssertionError("Unexpected gate at " + t);
                    }
                }
                if (count != 2 * (window / 1000) || feed.open() || feed.completed() != count) {
                    throw new AssertionError("Incomplete pair at " + window + " step " + step);
                }
            }
        }
        PairedFeed f = new PairedFeed();
        if (f.update(0, false, true) || !f.update(10, true, true)
                || f.update(100, false, false) || f.update(219, true, true)
                || f.update(220, false, true) || !f.update(300, true, true)
                || f.update(520, true, true) || f.update(919, true, true)
                || !f.update(920, true, true)) throw new AssertionError("Recovery timing");
        System.out.println("Paired feed windows and recovery passed");
    }
}
