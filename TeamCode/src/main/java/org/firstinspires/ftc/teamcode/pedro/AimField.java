package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresets;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

/** Panels Field overlay. Coordinates are Pedro inches, headings are CCW radians. */
public final class AimField {
    private static final String BODY = "#42e5ff", EDGE = "#101925";
    private static final String LOCK = "#87ff68", SEARCH = "#ffbe42";
    private static final String CLEAR = "transparent";
    private boolean disabled;

    // The pivot carries the robot heading in the same frame as the aim point.
    // Signed forward-to-ray angle is invariant under the standalone field transform.
    static double angleDegrees(Pose pivot, Pose aim) {
        if (pivot == null || aim == null) return Double.NaN;
        double dx = aim.x() - pivot.x(), dy = aim.y() - pivot.y();
        if (!Double.isFinite(dx + dy + pivot.heading()) || Math.hypot(dx, dy) < 1e-6)
            return Double.NaN;
        double c = Math.cos(pivot.heading()), s = Math.sin(pivot.heading());
        return Math.toDegrees(Math.atan2(c*dy - s*dx, c*dx + s*dy));
    }

    public void update(Pose fieldPose, Pose pivot, Pose aim, boolean confirmed) {
        if (disabled) return;
        try {
            FieldManager field = PanelsField.INSTANCE.getField();
            if (!field.getShouldUpdateCanvas()) return;
            double degrees = angleDegrees(pivot, aim);
            double range = Double.isFinite(degrees)
                    ? Math.hypot(aim.x() - pivot.x(), aim.y() - pivot.y()) : Double.NaN;
            draw(field, fieldPose, degrees, range, confirmed);
            field.update();
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            panels.addData("Aim from forward (deg, + left)", Double.isFinite(degrees)
                    ? String.format(java.util.Locale.US, "%+.1f", degrees) : "No aim point");
            panels.update();
        } catch (RuntimeException error) {
            // A disconnected dashboard must never interrupt drive or feed control.
            disabled = true;
            RobotLog.ee("AimField", error, "Field overlay disabled for this OpMode");
        }
    }

    public void clear() {
        if (disabled) return;
        try {
            FieldManager field = PanelsField.INSTANCE.getField();
            field.setLastUpdate(0); // STOP can arrive between the 100 ms canvas updates.
            update(null, null, null, false);
        } catch (RuntimeException error) {
            RobotLog.ee("AimField", error, "Could not clear field overlay");
        }
    }

    static void draw(FieldManager field, Pose pose, double degrees, double range, boolean confirmed) {
        field.getCanvas().reset();
        field.setOffsets(FieldPresets.INSTANCE.getPEDRO_PATHING());
        if (pose == null || !Double.isFinite(pose.x() + pose.y() + pose.heading())) return;
        openings(field, false, "#ff6379");
        openings(field, true, "#569aff");

        // Schematic chassis and front intake bar, not a swept clearance envelope.
        Pose fl = pose.compose(new Pose(7.8, 6.7)), fr = pose.compose(new Pose(7.8, -6.7));
        Pose bl = pose.compose(new Pose(-7.8, 6.7)), br = pose.compose(new Pose(-7.8, -6.7));
        line(field, fl, bl, BODY, 1);
        line(field, bl, br, BODY, 1);
        line(field, br, fr, BODY, 1);
        line(field, fl, fr, "white", 1.4);
        Pose front = pose.compose(new Pose(11, 0));
        line(field, pose.compose(new Pose(7.8, 3)), front, "white", 1);
        line(field, pose.compose(new Pose(7.8, -3)), front, "white", 1);

        Pose pivot = Constants.turretPivot(pose);
        if (Double.isFinite(degrees) && Double.isFinite(range) && range > 0) {
            double bearing = pose.heading() + Math.toRadians(degrees);
            double x = Math.cos(bearing), y = Math.sin(bearing);
            double wall = Math.min(toWall(pivot.x(), x), toWall(pivot.y(), y));
            double distance = Math.min(range, wall);
            String color = confirmed ? LOCK : SEARCH;
            if (distance > 0 && Double.isFinite(distance)) {
                angleMark(field, pivot, degrees, color);
                Pose end = new Pose(pivot.x() + distance*x, pivot.y() + distance*y);
                line(field, pivot, end, EDGE, 1.5);
                line(field, pivot, end, color, .8);
                circle(field, end, 1.65, EDGE, color, .7);
            }
        }
        circle(field, pivot, 1.5, EDGE, BODY, .65);
        field.clearStyle();
    }

    private static void angleMark(FieldManager field, Pose pivot, double degrees, String color) {
        // Short white reference and a signed arc inside the chassis.
        Pose previous = pivot.compose(new Pose(5.5, 0));
        line(field, pivot, previous, "white", .5);
        int steps = (int) Math.ceil(Math.abs(degrees) / 15);
        for (int i = 1; i <= steps; i++) {
            double a = Math.toRadians(degrees * i / steps);
            Pose point = pivot.compose(new Pose(5.5 * Math.cos(a), 5.5 * Math.sin(a)));
            line(field, previous, point, color, .48);
            previous = point;
        }
        // Panels Field has line and circle primitives but no text primitive.
        // Put the degree readout in the corner opposite the robot.
        double x = pivot.x() < Constants.FIELD_CENTER_IN ? 115 : 4;
        double y = pivot.y() < Constants.FIELD_CENTER_IN ? 136 : 8;
        int tenths = (int) Math.round(degrees * 10);
        field.setStyle(CLEAR, EDGE, 10);
        field.moveCursor(x - 1, y);
        field.line(x + 26, y);
        field.setOutline(color, .65);
        if (tenths != 0) {
            field.moveCursor(x, y);
            field.line(x + 3, y);
            if (tenths > 0) {
                field.moveCursor(x + 1.5, y - 1.5);
                field.line(x + 1.5, y + 1.5);
            }
        }
        int n = Math.abs(tenths);
        if (n >= 1000) digit(field, x + 5, y, n / 1000);
        if (n >= 100) digit(field, x + 10, y, n / 100 % 10);
        digit(field, x + 15, y, n / 10 % 10);
        digit(field, x + 21, y, n % 10);
        circle(field, new Pose(x + 19.4, y - 2.8), .45, color, CLEAR, 0);
        circle(field, new Pose(x + 25.7, y + 2.8), .7, CLEAR, color, .45);
    }

    private static final int[] DIGITS = {63, 6, 91, 79, 102, 109, 125, 7, 127, 111};
    private static final int[][] SEGMENTS = {
        {0,3,3,3}, {3,3,3,0}, {3,0,3,-3}, {3,-3,0,-3},
        {0,-3,0,0}, {0,0,0,3}, {0,0,3,0}
    };

    private static void digit(FieldManager field, double x, double y, int value) {
        for (int i = 0; i < SEGMENTS.length; i++) {
            if ((DIGITS[value] & (1 << i)) == 0) continue;
            int[] segment = SEGMENTS[i];
            field.moveCursor(x + segment[0], y + segment[1]);
            field.line(x + segment[2], y + segment[3]);
        }
    }

    private static double toWall(double coordinate, double direction) {
        if (Math.abs(direction) < 1e-9) return Double.POSITIVE_INFINITY;
        return ((direction > 0 ? 2 * Constants.FIELD_CENTER_IN : 0) - coordinate) / direction;
    }

    private static void openings(FieldManager field, boolean blue, String color) {
        circle(field, Constants.hiveCellTarget(true, blue), 3, CLEAR, color, .65);
        circle(field, Constants.hiveCellTarget(false, blue), 3, CLEAR, color, .65);
    }

    private static void line(FieldManager field, Pose a, Pose b, String color, double width) {
        field.setStyle(CLEAR, color, width);
        field.moveCursor(a.x(), a.y());
        field.line(b.x(), b.y());
    }

    private static void circle(FieldManager field, Pose p, double radius, String fill,
                               String outline, double width) {
        field.setStyle(fill, outline, width);
        field.moveCursor(p.x(), p.y());
        field.circle(radius);
    }
}
