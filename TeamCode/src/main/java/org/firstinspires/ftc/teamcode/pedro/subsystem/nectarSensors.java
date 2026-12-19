package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.DistanceSensor;

/**
 * Two REV color sensors (colorLeft, colorRight). NECTAR is the red or blue ball; POLLEN is yellow.
 * A sensor sees NECTAR when something is close and its color is clearly red or clearly blue.
 */
public class nectarSensors {
    /** A ball closer than this to the sensor counts as present (REV V3 distance, cm). TUNE. */
    public static double NEAR_CM = 5.0;
    /** How much one channel must exceed the others to count as red/blue (yellow has red ~ green). */
    public static double DOMINANCE = 1.4;

    private NormalizedColorSensor left;
    private NormalizedColorSensor right;

    public enum BallPresence {
        PRESENT, EMPTY, UNKNOWN
    }

    public void init(HardwareMap hardwareMap) {
        left = hardwareMap.tryGet(NormalizedColorSensor.class, "colorLeft");
        right = hardwareMap.tryGet(NormalizedColorSensor.class, "colorRight");
    }

    /** Detects a nearby ball of any color. Both sensors must report clear to confirm empty. */
    public BallPresence ballPresence() {
        double leftCm = distanceCm(left);
        double rightCm = distanceCm(right);
        if (isNear(leftCm) || isNear(rightCm)) {
            return BallPresence.PRESENT;
        }
        return leftCm > NEAR_CM && rightCm > NEAR_CM ? BallPresence.EMPTY : BallPresence.UNKNOWN;
    }

    private static double distanceCm(NormalizedColorSensor sensor) {
        return sensor instanceof DistanceSensor
                ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : Double.NaN;
    }

    private static boolean isNear(double cm) {
        return cm >= 0 && cm <= NEAR_CM;
    }

    /** True if either sensor currently sees a red or blue NECTAR. */
    public boolean nectarPresent(Telemetry telemetry) {
        boolean l = sees(left, "L", telemetry);
        boolean r = sees(right, "R", telemetry);
        return l || r;
    }

    private static boolean sees(NormalizedColorSensor sensor, String label, Telemetry telemetry) {
        if (sensor == null) {
            telemetry.addData("Color " + label, "missing from robot config");
            return false;
        }
        double cm = 0;
        if (sensor instanceof DistanceSensor) {
            cm = ((DistanceSensor) sensor).getDistance(DistanceUnit.CM);
        }
        NormalizedRGBA c = sensor.getNormalizedColors();
        boolean near = !Double.isNaN(cm) && cm <= NEAR_CM;
        boolean red = c.red > DOMINANCE * c.green && c.red > DOMINANCE * c.blue;
        boolean blue = c.blue > DOMINANCE * c.red && c.blue > DOMINANCE * c.green * 0.85;
        String reading;
        if (!near) {
            reading = "none";
        } else if (red) {
            reading = "RED nectar";
        } else if (blue) {
            reading = "BLUE nectar";
        } else {
            reading = "pollen/other";
        }
        telemetry.addData("Color " + label, "%.1f cm  r%.3f g%.3f b%.3f  %s", cm,
                c.red, c.green, c.blue, reading);
        return near && (red || blue);
    }
}
