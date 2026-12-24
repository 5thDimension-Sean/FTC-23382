package org.firstinspires.ftc.teamcode.pedro.subsystem;

/** One selector per camera. Only a confirmed row can start automatic feed. */
public final class HiveTarget {
    public enum Row { AUDIENCE, SCORING_TABLE, UNKNOWN, AMBIGUOUS }

    public static int firstId(boolean blue, boolean audience) {
        return blue ? (audience ? 38 : 42) : (audience ? 34 : 30);
    }

    public static Row rowForId(boolean blue, int id) {
        int audience = id - firstId(blue, true);
        int table = id - firstId(blue, false);
        if (audience >= 0 && audience < 4) return Row.AUDIENCE;
        if (table >= 0 && table < 4) return Row.SCORING_TABLE;
        return Row.UNKNOWN;
    }

    public static Row classify(boolean audienceUp, boolean audienceDown,
                               boolean tableUp, boolean tableDown) {
        if ((audienceUp && (audienceDown || tableUp)) || (tableUp && tableDown))
            return Row.AMBIGUOUS;
        return audienceUp ? Row.AUDIENCE : tableUp ? Row.SCORING_TABLE : Row.UNKNOWN;
    }

    // Coast on odometry only while the selected row is still valid.
    private static final long ROW_LIFETIME_NS = 300_000_000L;
    private Row selected, pending;
    private boolean blue, confirmed;
    private double frame;
    private long lastSeen, pendingSince;

    public void reset() {
        selected = pending = null;
        confirmed = false;
    }

    public boolean update(boolean isBlue, boolean hint, Row row, double timestamp, long now) {
        if (blue != isBlue || (selected != null && now - lastSeen > ROW_LIFETIME_NS)) reset();
        blue = isBlue;
        confirmed = false;
        if (row == Row.UNKNOWN || row == Row.AMBIGUOUS || !Double.isFinite(timestamp) || timestamp <= 0) {
            pending = null;
        } else if (row == selected) {
            confirmed = true;
            pending = null;
        } else if (row != pending || now - pendingSince > 150_000_000L || timestamp < frame) {
            pending = row;
            pendingSince = now;
            frame = timestamp;
        } else if (timestamp > frame) {
            selected = row;
            confirmed = true;
            pending = null;
        }
        if (confirmed) lastSeen = now;
        return selected == null ? hint : selected == Row.AUDIENCE;
    }

    public boolean confirmed() { return confirmed; }

    public boolean permitsFeed(boolean alreadyOpen, boolean missing, long now) {
        return confirmed || (alreadyOpen && missing && selected != null && now >= lastSeen
                && now - lastSeen <= ROW_LIFETIME_NS);
    }
}
