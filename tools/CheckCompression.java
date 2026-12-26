package org.firstinspires.ftc.teamcode.pedro;

import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.List;

public final class CheckCompression {
    public static void main(String[] args) throws Exception {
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
