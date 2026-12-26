package org.firstinspires.ftc.teamcode.pedro;

import android.os.SystemClock;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.subsystem.TunerRunLog;

import java.util.ArrayList;
import java.util.List;

/** Read existing hub inputs only. No device direction, servo or motor changes. */
@TeleOp(name = "Ramp Sensor Finder", group = "Test")
public final class RampSensorFinder extends LinearOpMode {
    private static final int ANALOG = 4, DIGITAL = 8;
    private static final int STEP_MS = 4000, STEPS = 6;

    @Override public void runOpMode() throws InterruptedException {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        List<String> columns = new ArrayList<>();
        columns.add("step");
        columns.add("requested_blocked");
        for (LynxModule hub : hubs) {
            String prefix = "hub" + hub.getModuleAddress();
            for (int i = 0; i < ANALOG; i++) columns.add(prefix + "_A" + i + "_V");
            for (int i = 0; i < DIGITAL; i++) columns.add(prefix + "_D" + i);
        }
        TunerRunLog log = new TunerRunLog("RampFinder", columns.toArray(new String[0]));
        double[] values = new double[columns.size()];
        long start = -1;
        log.start();
        try {
            while (!isStopRequested()) {
                long now = SystemClock.elapsedRealtime();
                if (start < 0 && isStarted()) start = now;
                long elapsed = start < 0 ? 0 : now - start;
                int step = start < 0 ? -1 : (int) Math.min(STEPS, elapsed / STEP_MS);
                boolean blocked = step >= 0 && step % 2 == 1;
                values[0] = step;
                values[1] = blocked ? 1 : 0;
                if (step < 0) telemetry.addLine("Clear the sensor, then press START");
                else if (step == STEPS) telemetry.addLine("Done - remove ball and press STOP");
                else telemetry.addData("Cycle " + (step / 2 + 1) + "/3", "%s  %d s",
                        blocked ? "BLOCK (green)" : "CLEAR (red)", 4 - (elapsed % STEP_MS) / 1000);

                int pos = 2;
                for (LynxModule hub : hubs) {
                    LynxModule.BulkData data = hub.getBulkData();
                    String name = "Hub " + hub.getModuleAddress();
                    if (data.isFake()) {
                        telemetry.addLine(name + " read failed");
                        for (int i = 0; i < ANALOG + DIGITAL; i++) values[pos++] = Double.NaN;
                        continue;
                    }
                    int base = pos;
                    for (int i = 0; i < ANALOG; i++) values[pos++] = data.getAnalogInputVoltage(i);
                    StringBuilder bits = new StringBuilder();
                    for (int i = 0; i < DIGITAL; i++) {
                        int bit = data.getDigitalChannelState(i) ? 1 : 0;
                        values[pos++] = bit;
                        bits.append(bit);
                    }
                    telemetry.addData(name + " A0-3", "%.2f %.2f %.2f %.2f V",
                            values[base], values[base + 1], values[base + 2], values[base + 3]);
                    telemetry.addData(name + " D0-7", bits.toString());
                }
                log.record(false, values);
                telemetry.addData("RampFinder log", log.status());
                telemetry.update();
                sleep(40);
            }
        } finally {
            log.close();
        }
    }
}
