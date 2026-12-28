package org.firstinspires.ftc.teamcode.pedro;

import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.List;

public final class CheckCompression {
    public static void main(String[] args) throws Exception {
        IntakeCompression.Battery battery = new IntakeCompression.Battery();
        if (battery.stable(0)) throw new AssertionError("missing voltage");
        for (int ms = 0; ms <= 300; ms += 100) battery.sample(ms, 13.0 - ms / 1000.0);
        if (!battery.stable(300)) throw new AssertionError("normal variation");
        battery.sample(400, 11.8);
        if (battery.stable(400)) throw new AssertionError("sag");
        for (int ms = 500; ms <= 700; ms += 100) battery.sample(ms, 11.9);
        if (!battery.stable(700) || battery.minimum() != 11.8) throw new AssertionError("recovery");
        if (battery.stable(1000)) throw new AssertionError("stale voltage");
        battery.sample(1000, 11.9);
        if (battery.stable(1000)) throw new AssertionError("sampling gap");
        battery.sample(1100, Double.NaN);
        if (battery.stable(1100) || !Double.isNaN(battery.volts())) throw new AssertionError("invalid voltage");
        for (int ms = 1200; ms <= 1500; ms += 100) battery.sample(ms, 12.3);
        battery.sample(1600, 13.0);
        if (battery.stable(1600)) throw new AssertionError("voltage rebound");
        IntakeCompression c = new IntakeCompression();
        for (int t = 1000; t <= 3000; t += 20) {
            boolean load = t >= 2000;
            c.update(t, true, 1400, load ? 1290 : 1400, 1370, load ? 2.5 : 1.6, 5);
            if (!load && c.detected()) throw new AssertionError("empty");
        }
        if (!c.detected()) throw new AssertionError("missed load");
        c.update(3020, false, 1400, 1280, 1340, 2.6, 10);
        if (c.detected()) throw new AssertionError("reverse");
        for (int t = 3100; t < 4300; t += 20) c.update(t, true, 1400, 0, 0, 9, 0);
        if (c.detected()) throw new AssertionError("stall");
        // TeleOp can run at 50 ms per loop while tracking the goal and driving.
        c = new IntakeCompression();
        int windows = 0;
        for (int t = 0; t <= 1000; t += 50) {
            c.update(t, true, 1400, 1160, 1180, 4.3, 4, true, true);
            if (c.newWindow()) {
                if (!c.detected()) throw new AssertionError("short TeleOp load window");
                windows++;
            }
        }
        if (windows < 3) throw new AssertionError("insufficient TeleOp samples");
        c.update(1050, true, 1300, 1160, 1180, 4.3, 4, true, true);
        if (c.sampling()) throw new AssertionError("reduced pickup must use the beam alone");
        System.out.println("Compression checks passed");
        for (String file : args) {
            List<String> rows = Files.readAllLines(Paths.get(file));
            List<String> keys = Arrays.asList(rows.remove(0).split(","));
            c = new IntakeCompression();
            System.out.print(file);
            for (String row : rows) {
                String[] values = row.split(",");
                java.util.function.ToDoubleFunction<String> val =
                        key -> Double.parseDouble(values[keys.indexOf(key)]);
                double time = val.applyAsDouble("time_s");
                boolean previous = c.detected();
                c.update(Math.round(time * 1000), val.applyAsDouble("intake_direction") == 1
                                && val.applyAsDouble("blocker_command") == 0.47,
                        val.applyAsDouble("target_tps"), val.applyAsDouble("left_tps"),
                        val.applyAsDouble("right_tps"), val.applyAsDouble("left_A") + val.applyAsDouble("right_A"),
                        (long) val.applyAsDouble("current_age_ms"));
                if (previous != c.detected()) System.out.printf(" %.2fs=%s", time, c.detected());
            }
            System.out.println();
        }
    }
}
