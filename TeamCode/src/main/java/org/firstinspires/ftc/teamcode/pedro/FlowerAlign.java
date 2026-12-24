package org.firstinspires.ftc.teamcode.pedro;

/** Center the intake between two learned green posts in a 320x240 image. */
public final class FlowerAlign {
    public static final int COLOR_ID = 1;
    public static final int CENTER_X = 160;
    private static final long MAX_AGE_NS = 200_000_000L;
    private static final int TOLERANCE = 8;
    private int previous = -1;
    private int center = -1;
    private long captured;
    private String status = "Searching";

    public static final class Frame {
        private int x, y, height, count, midpoint = -1;

        public void add(int id, int cx, int cy, int w, int h) {
            if (id != COLOR_ID || w < 3 || h < 18 || h < 2 * w
                    || cx < 0 || cx >= 320 || cy < 0 || cy >= 240) return;
            if (++count == 1) {
                x = cx;
                y = cy;
                height = h;
            } else if (count == 2) {
                int large = Math.max(h, height);
                int spacing = Math.abs(cx - x);
                if (Math.min(h, height) >= large * 0.6 && Math.abs(cy - y) <= large * 0.3
                        && spacing >= 6 && spacing <= large * 1.5) {
                    midpoint = (cx + x) / 2;
                }
            }
        }
    }

    public void reset() {
        center = previous = -1;
        status = "Searching";
    }

    public void observe(Frame frame, long started) {
        int next = frame.count == 2 ? frame.midpoint : -1;
        boolean confirmed = previous >= 0 && next >= 0 && Math.abs(next - previous) <= 32
                && started > captured && started - captured <= MAX_AGE_NS;
        captured = started;
        previous = next;
        center = confirmed ? next : -1;
        status = next < 0 ? "Need two green posts, found " + frame.count
                : !confirmed ? "Confirming" : Math.abs(center - CENTER_X) <= TOLERANCE
                ? "Centered" : center > CENTER_X ? "Right" : "Left";
    }

    public double strafeRight(long now) {
        if (now < captured || now - captured > MAX_AGE_NS) reset();
        int error = center - CENTER_X;
        if (center < 0 || Math.abs(error) <= TOLERANCE) return 0;
        return Math.copySign(Math.min(0.20, 0.08 + 0.0015 * (Math.abs(error) - TOLERANCE)), error);
    }

    public String status() {
        return center < 0 ? status : status + " x=" + center;
    }
}
