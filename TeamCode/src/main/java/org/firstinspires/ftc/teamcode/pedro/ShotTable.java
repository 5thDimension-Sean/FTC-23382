package org.firstinspires.ftc.teamcode.pedro;

/** Closest horizontal ball-to-Hive distance in inches, encoder ticks/s, flight time in seconds. */
public final class ShotTable {
    // Add measured rows in increasing distance order. Use 0 for unknown flight time.
    public static final ShotTable MATCH = new ShotTable(new double[][] {
        {48, 1460, 0},
        {60, 1480, 0},
        {70, 1600, 0},
        // Preserve the previous 70-83 in curve from 80 in onward.
        {80, 1630 + 160 * 10.0 / 13, 0},
        {83, 1790, 0},
    });
    // Stationary centerline predictions from shot-sim/physics.js. Flight times are
    // modeled, never treated as match measurements. Match uses only the time column.
    public static final ShotTable HIVE_V1 = new ShotTable(new double[][] {
        {36, 1460, .5267}, {40, 1474, .5796}, {44, 1497, .6281},
        {48, 1524, .6730}, {52, 1553, .7152}, {56, 1585, .7550},
        {60, 1617, .7928}, {64, 1650, .8289}, {68, 1683, .8635},
        {70, 1699, .8802}, {72, 1716, .8967}, {76, 1748, .9288},
        {80, 1781, .9597}, {83, 1805, .9823}, {86, 1829, 1.0044},
        {90, 1861, 1.0331}
    });

    // Competition curve before the 48 in alignment. The 76-79 in tape measurement
    // is a provisional proxy for tag range. Hold the predicted 1640 TPS
    // through the 96.64 in corner, rounded up to 97 in for the range gate.
    public static final double TRIAL_PRESET_TPS = 1410;
    public static final ShotTable TRIAL_UNALIGNED = new ShotTable(new double[][] {
        {36, 1440, 0}, {52, 1440, 0}, {60, 1460, 0},
        {70, 1500, 0}, {77.5, 1590, 0}, {90, 1640, 0}, {97, 1640, 0}
    });

    // Outside curve includes +50 TPS. Middle columns now keep +30 of that boost.
    // Use the robot center,
    // never the virtual intercept or the standalone odometry origin, for tile selection.
    private static double smoothStep(double fraction) {
        double u = Math.max(0, Math.min(1, fraction));
        return u * u * (3 - 2 * u);
    }

    // Middle two columns span both walls. Fade in over six inches on either side.
    private static double outsideWeight(double x) {
        return smoothStep((Math.abs(x - 72) - 24) / 6);
    }

    // TeleOp test only. Keep the base table shared with autonomous unchanged.
    public static double cornerTestBoost(double effectiveInches) {
        if (!Double.isFinite(effectiveInches)) return 0;
        return 60 * smoothStep((effectiveInches - 90) / (96.64 - 90));
    }

    // Competition TeleOp at 1000 TPS transfer speed. Use at most one trim step
    // even when a long shot also originates inside a corner tile.
    public static double rapidFeedBoost(double inches, boolean zoneKnown, double x, double y) {
        if (!Double.isFinite(inches) || inches <= 0) return 0;
        double weight = smoothStep((inches - 54) / 20);
        if (zoneKnown && x >= 0 && x <= 144 && y >= 0 && y <= 144) {
            double toCorner = Math.max(Math.min(x, 144 - x), Math.min(y, 144 - y));
            weight = Math.max(weight, smoothStep((48 - toCorner) / 24));
        }
        return 20 * weight;
    }

    public static double trialZoneAdjustment(boolean fieldKnown, double x, double y, boolean centerHeld) {
        if (!fieldKnown || !Double.isFinite(x) || !Double.isFinite(y)) return centerHeld ? -20 : 0;
        return 20 * (outsideWeight(x) - 1);
    }

    // Positive field X is right on the audience-side field diagram.
    // Positive trim turns left. Fade in over the first six inches of the top-right tile.
    public static double redNectarTrimDegrees(double x, double y, boolean blue, boolean audience) {
        if (blue || audience || !Double.isFinite(x) || !Double.isFinite(y)) return 0;
        return -2.0 * smoothStep((Math.min(x, y) - 120) / 6);
    }

    public static double trialAimShift(double robotX, double robotY, double openingX) {
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY) || !Double.isFinite(openingX)) return 0;
        double side = 2 * smoothStep((openingX - robotX + 6) / 12) - 1;
        return 6 * outsideWeight(robotX) * side;
    }

    public Solution trialShot(double dx, double dy, double vx, double vy,
                              boolean aligned, double correction) {
        if (aligned) return trialIntercept(dx, dy, vx, vy, correction);
        // Evaluate speed at the same intercept as aim. Subtracting stationary
        // model TPS from a constant preset used to amplify target swings.
        return TRIAL_UNALIGNED.trialIntercept(dx, dy, vx, vy, 0);
    }

    /** Extend only driver shots. Auto retains its tested intercept limits. */
    public Solution teleOpShot(double dx, double dy, double vx, double vy,
                               boolean aligned, double correction) {
        ShotTable curve = aligned ? this : TRIAL_UNALIGNED;
        return curve.solveIntercept(dx, dy, vx, vy, aligned ? correction : 0, true);
    }

    // Use the 52-60 slope and a rounded 77.5-90 slope outside the original map.
    // Retain the corner boost separately so the total is continuous at 97 inches.
    public double extendedSpeed(double inches) {
        if (rows.length == 0) return Double.NaN;
        double[] first = rows[0], last = rows[rows.length - 1];
        if (inches < first[0]) return first[1] + (inches - first[0]) * 2.5;
        if (inches > last[0]) return last[1] + (inches - last[0]) * 4;
        return ticksPerSecond(inches);
    }

    private static double trialFlightTime(double range) {
        if (range < 36) return HIVE_V1.interpolate(36, 2) * range / 36;
        if (range <= 90) return HIVE_V1.interpolate(range, 2);
        // Provisional extension of the final 86-90 in model slope for corner lead.
        double end = HIVE_V1.interpolate(90, 2);
        return end + (range - 90) * (end - HIVE_V1.interpolate(86, 2)) / 4;
    }

    /** Use the same virtual target for flywheel speed and turret lead.
     * Keep the 48 inch reference correction radial, separate from bearing.
     * Re-recorded TPS values still use the original modeled flight times.
     * Return null when no supported intercept exists. */
    public Solution trialIntercept(double dx, double dy, double vx, double vy, double correction) {
        return solveIntercept(dx, dy, vx, vy, correction, false);
    }

    private Solution solveIntercept(double dx, double dy, double vx, double vy,
                                    double correction, boolean fullField) {
        double length = Math.hypot(dx, dy);
        if (!Double.isFinite(length) || length < (fullField ? 1e-6 : 1) || !Double.isFinite(correction)
                || !Double.isFinite(vx) || !Double.isFinite(vy)) return null;
        if (Math.hypot(vx, vy) < 1) vx = vy = 0;
        ShotTable bounds = this == TRIAL_UNALIGNED ? TRIAL_UNALIGNED : HIVE_V1;
        double lo = bounds.rows[0][0], hi = bounds.rows[bounds.size() - 1][0];
        double corrected = length + correction;
        if (fullField) {
            // The farthest field corner is ~126 inches from an opening. Allow lead beyond it.
            lo = 0;
            hi = 144;
        }
        if (!Double.isFinite(corrected) || corrected <= 0 || corrected < lo || corrected > hi) return null;
        double scale = corrected / length;
        // Solve |D - V t(r)| = r. Avoid extrapolating beyond either table endpoint.
        for (int i = 0; i < 26; i++) {
            double r = (lo + hi) * 0.5;
            double t = trialFlightTime(r);
            double x = dx * scale - vx * t, y = dy * scale - vy * t;
            if (Math.hypot(x, y) > r) lo = r;
            else hi = r;
        }
        double r = vx == 0 && vy == 0 ? corrected : (lo + hi) * 0.5;
        double t = trialFlightTime(r);
        double x = dx * scale - vx * t, y = dy * scale - vy * t;
        double speed = fullField ? extendedSpeed(r) : ticksPerSecond(r);
        if (Math.abs(Math.hypot(x, y) - r) > .001 || !Double.isFinite(speed)) return null;
        return new Solution(x - dx, y - dy, r, Math.round(speed), t,
                !fullField || !covers(r) || !bounds.covers(r));
    }

    public static final ShotTable UNREFERENCED = new ShotTable(new double[0][]);

    // Continuous feed has no per-ball blocker event. Re-evaluate from the current pose.
    public static final double RELEASE_DELAY_SEC = 0;
    private static final double ESTIMATED_FLIGHT_SEC = 0.60;
    // Approximate local slope for the preset zones until measured rows are available.
    private static final double ESTIMATED_TPS_PER_IN = 4.5;
    private static final double MAX_ESTIMATED_TRIM = 100;

    private final double[][] rows;

    public ShotTable(double[][] samples) {
        rows = new double[samples.length][];
        double previous = 0;
        for (int i = 0; i < samples.length; i++) {
            double[] row = samples[i];
            if (row.length != 3 || !Double.isFinite(row[0]) || row[0] <= previous
                    || !Double.isFinite(row[1]) || row[1] <= 0
                    || !Double.isFinite(row[2]) || row[2] < 0) {
                throw new IllegalArgumentException("Invalid or unordered shot sample " + i);
            }
            rows[i] = row.clone();
            previous = row[0];
        }
    }

    public int size() {
        return rows.length;
    }

    // Re-sampling the same field mark replaces the old setting despite odometry jitter.
    public ShotTable record(double inches, double target) {
        java.util.List<double[]> points = new java.util.ArrayList<>();
        for (double[] row : rows) {
            if (Math.abs(row[0] - inches) > 2) points.add(row);
        }
        int index = 0;
        while (index < points.size() && points.get(index)[0] < inches) index++;
        points.add(index, new double[]{inches, target, 0});
        return new ShotTable(points.toArray(new double[points.size()][]));
    }

    /** Import the previous Hub table once, retaining custom ranges and flight times. */
    public static ShotTable fromV1(String data, boolean fourFootCorrected) {
        if (data.isEmpty()) return MATCH;
        ShotTable old = decode(data);
        for (double[] row : old.rows) {
            if (!fourFootCorrected && row[0] == 48 && row[1] == 1560 && row[2] == 0) {
                row[1] = 1460;
            }
            row[1] += 30;
        }
        return restoreShortSpeeds(old);
    }

    public static ShotTable fromV2(String data) {
        return data.isEmpty() ? MATCH : restoreShortSpeeds(decode(data));
    }

    private static ShotTable restoreShortSpeeds(ShotTable old) {
        java.util.List<double[]> updated = new java.util.ArrayList<>();
        for (double[] row : old.rows) {
            if (row[0] > 80 && !updated.isEmpty() && updated.get(updated.size() - 1)[0] < 80) {
                updated.add(new double[]{80, old.ticksPerSecond(80), old.interpolate(80, 2)});
            }
            updated.add(new double[]{row[0], row[0] < 80 ? row[1] - 30 : row[1], row[2]});
        }
        return new ShotTable(updated.toArray(new double[updated.size()][]));
    }

    public String encode() {
        StringBuilder text = new StringBuilder();
        for (double[] row : rows) {
            text.append(row[0]).append(',').append(row[1]).append(',').append(row[2]).append(';');
        }
        return text.toString();
    }

    public static ShotTable decode(String data) {
        if (data.isEmpty()) return MATCH;
        String[] entries = data.split(";");
        double[][] points = new double[entries.length][3];
        for (int i = 0; i < entries.length; i++) {
            String[] fields = entries[i].split(",");
            if (fields.length != 3) throw new IllegalArgumentException("Invalid shot sample");
            for (int j = 0; j < 3; j++) points[i][j] = Double.parseDouble(fields[j]);
        }
        return new ShotTable(points);
    }

    public boolean covers(double inches) {
        return rows.length >= 2 && inches >= rows[0][0] && inches <= rows[rows.length - 1][0];
    }

    private double interpolate(double inches, int column) {
        if (!covers(inches)) return Double.NaN;
        int i = 1;
        while (rows[i][0] < inches) i++;
        double[] a = rows[i - 1], b = rows[i];
        if (inches == a[0]) return a[column];
        if (inches == b[0]) return b[column];
        if (column == 2 && (a[2] == 0 || b[2] == 0)) return 0;
        double fraction = (inches - a[0]) / (b[0] - a[0]);
        return a[column] + fraction * (b[column] - a[column]);
    }

    public double ticksPerSecond(double inches) {
        return interpolate(inches, 1);
    }

    public static final double INNER_CORNER_TPS = 1470;

    /** Reflect the robot center before applying the pivot offset for the TeleOp speed table. */
    public static double blueMapX(double x, boolean blue) {
        return blue ? x : 144 - x;
    }

    /** Robot-center quarter disks extending from the inner corners toward the alliance wall. */
    public static boolean inInnerCorner(double x, double y, boolean blue) {
        double outward = blueMapX(x, blue) - 96;
        double towardEnd = Math.abs(y - 72) - 24;
        return outward >= 0 && towardEnd >= 0
                && outward * outward + towardEnd * towardEnd <= 24 * 24;
    }

    /** Robot-center triangle (24,124), (22,144), (45,144), with a soft edge. */
    public static double blueScoreTableTrim(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || y < 124 || y > 144) return 0;
        double height = y - 124;
        double left = 24 - 0.10 * height;
        double right = 24 + 1.05 * height;
        double inside = Math.min(x - left, right - x);
        return -20 * Math.max(0, Math.min(1, inside / 3));
    }

    /** Limit the close-range preset in either corner on the driver's alliance wall. */
    public static double ownCornerPreset(double wallDistance, double fieldY, double preset) {
        if (wallDistance >= 0 && wallDistance <= 48 && (fieldY <= 48 || fieldY >= 96)) {
            return Math.min(preset, 1520);
        }
        return preset;
    }

    /** Stationary baseline adjustment for straight-on shots from either alliance wall.
     * Fade out over one foot in either direction. Keep faster presets intact.
     */
    public static double allianceWallBoost(double wallDistance, double distanceAlongWall, double stationaryTps) {
        if (!Double.isFinite(wallDistance) || !Double.isFinite(distanceAlongWall)
                || !Double.isFinite(stationaryTps)) return 0;
        double width = Math.max(0, Math.min(1, (24 - wallDistance) / 12));
        double alignment = Math.max(0, Math.min(1, (20 - Math.abs(distanceAlongWall)) / 12));
        return width * alignment * Math.max(0, 1520 - stationaryTps);
    }

    public static final class Solution {
        public final double offsetX, offsetY, distance, tps, leadSeconds;

        public final boolean estimated;

        private Solution(double x, double y, double range, double speed, double lead) {
            this(x, y, range, speed, lead, false);
        }

        private Solution(double x, double y, double range, double speed, double lead, boolean estimated) {
            this.estimated = estimated;
            offsetX = x;
            offsetY = y;
            distance = range;
            tps = speed;
            leadSeconds = lead;
        }
    }

    // Use measured timing when possible. Otherwise estimate only the change from the
    // stationary setting so a tuned preset stays exactly the same at rest.
    public Solution moving(double dx, double dy, double vx, double vy, double preset) {
        return moving(dx, dy, vx, vy, preset, 0);
    }

    // Apply the tape correction to the lookup only. Aim geometry stays pivot-relative.
    public Solution moving(double dx, double dy, double vx, double vy, double preset, double correction) {
        Solution measured = solve(dx, dy, vx, vy, RELEASE_DELAY_SEC, correction);
        if (measured.leadSeconds > 0) return measured;
        double range = measured.distance;
        double geometryRange = Math.hypot(dx, dy);
        double base = speedForRange(range, preset);
        Solution stationary = new Solution(0, 0, range, base, 0);
        if (!Double.isFinite(range) || geometryRange < 1 || !Double.isFinite(vx) || !Double.isFinite(vy)
                || Math.hypot(vx, vy) < 1) return stationary;
        // Gyrobotic Droids velocity compensation (oSVNTER_37A, section B).
        // At fixed flight time t, subtract pivot velocity from D/t. Multiplying
        // back by t gives one virtual target for both bearing and speed.
        double flight = ESTIMATED_FLIGHT_SEC;
        if (rows.length >= 2) {
            double modelRange = Math.max(HIVE_V1.rows[0][0],
                    Math.min(range, HIVE_V1.rows[HIVE_V1.size() - 1][0]));
            flight = HIVE_V1.interpolate(modelRange, 2);
        }
        double lead = flight + RELEASE_DELAY_SEC;
        // Limit closing compensation so extreme speeds cannot flip the turret.
        double ux = dx / geometryRange, uy = dy / geometryRange;
        double closing = vx * ux + vy * uy;
        double lateral = vy * ux - vx * uy;
        double forwardOffset = -Math.min(closing * lead, 0.8 * geometryRange);
        double sideOffset = -lateral * lead;
        double x = forwardOffset * ux - sideOffset * uy;
        double y = forwardOffset * uy + sideOffset * ux;
        double effective = Math.hypot(dx + x, dy + y) + correction;
        return new Solution(x, y, effective, movingSpeed(range, effective, preset), lead, true);
    }

    // Apply the physical range change to the alliance's calibrated speed map.
    public double movingSpeed(double range, double effective, double preset) {
        double trim = Math.max(-MAX_ESTIMATED_TRIM, Math.min(MAX_ESTIMATED_TRIM,
                ESTIMATED_TPS_PER_IN * (effective - range)));
        return speedForRange(effective, speedForRange(range, preset) + trim);
    }

    // Hold the last speed above the table. Allow an inch of jitter at the first point.
    public double speedForRange(double inches, double fallback) {
        if (rows.length < 2 || !Double.isFinite(inches) || inches < rows[0][0] - 1) return fallback;
        return ticksPerSecond(Math.max(rows[0][0], Math.min(rows[rows.length - 1][0], inches)));
    }

    // Field-frame displacement to the cell and pivot velocity in inches/s.
    public Solution solve(double dx, double dy, double vx, double vy, double delay) {
        return solve(dx, dy, vx, vy, delay, 0);
    }

    private Solution solve(double dx, double dy, double vx, double vy, double delay, double correction) {
        double range = Math.hypot(dx, dy) + correction;
        Solution stationary = new Solution(0, 0, range, ticksPerSecond(range), 0);
        if (!covers(range) || !Double.isFinite(vx) || !Double.isFinite(vy)
                || !Double.isFinite(delay) || delay < 0) return stationary;
        // Re-evaluate time at the compensated distance, assuming constant chassis velocity.
        for (int i = 0; i < 6; i++) {
            double flight = interpolate(range, 2);
            if (!(flight > 0)) return stationary;
            double lead = delay + flight;
            double x = -vx * lead, y = -vy * lead;
            double next = Math.hypot(dx + x, dy + y) + correction;
            if (!covers(next) || !(interpolate(next, 2) > 0)) return stationary;
            if (Math.abs(next - range) < 0.01) {
                return new Solution(x, y, next, ticksPerSecond(next), lead);
            }
            range = next;
        }
        return stationary;
    }
}
