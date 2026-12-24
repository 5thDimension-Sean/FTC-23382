package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Pinpoint Drift Check", group = "Tuners")
public class PinpointDriftCheck extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry.addLine("Keep still during IMU calibration");
        telemetry.update();
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        GoBildaPinpointDriver device = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        while (opModeInInit()) {
            localizer.update();
            panels.addData("Pinpoint", device.getDeviceStatus().toString());
            panels.update();
            telemetry.addData("Pinpoint", device.getDeviceStatus());
            telemetry.addLine("Keep still until READY. Start begins a 30 s sample.");
            telemetry.update();
            sleep(20);
        }

        telemetry.setAutoClear(false);
        ElapsedTime timer = new ElapsedTime();
        Pose start = null;
        int x0 = 0, y0 = 0;
        double lastHeading = 0, turn = 0, peak = 0, peakTurn = 0;
        boolean held = false, frozen = false;
        while (opModeIsActive()) {
            localizer.update();
            Pose p = localizer.pose();
            int x = device.getEncoderX(), y = device.getEncoderY();
            boolean pressed = gamepad1.a;
            if (device.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                telemetry.clearAll();
                panels.addData("Sample invalid", device.getDeviceStatus().toString());
                panels.update();
                telemetry.addData("Sample invalid - keep still", device.getDeviceStatus());
                telemetry.update();
                start = null;
            } else if (start == null || (pressed && !held)) {
                // Use a local baseline so a new sample never writes the Pinpoint pose.
                start = p;
                x0 = x;
                y0 = y;
                lastHeading = p.heading();
                turn = peak = peakTurn = 0;
                frozen = false;
                timer.reset();
            } else if (!frozen) {
                double seconds = timer.seconds();
                double dx = p.x() - start.x(), dy = p.y() - start.y();
                double c = Math.cos(start.heading()), s = Math.sin(start.heading());
                turn += Math.toDegrees(Math.IEEEremainder(p.heading() - lastHeading, 2 * Math.PI));
                lastHeading = p.heading();
                peak = Math.max(peak, Math.hypot(dx, dy));
                peakTurn = Math.max(peakTurn, Math.abs(turn));
                frozen = seconds >= 30;
                telemetry.clearAll();
                telemetry.addData("Sample", "%.2f s  %s", seconds, frozen ? "HELD" : "LIVE");
                telemetry.addData("Forward / left (in)", "%+.3f / %+.3f", c*dx + s*dy, -s*dx + c*dy);
                telemetry.addData("Turn (deg CCW)", "%+.2f", turn);
                telemetry.addData("Encoder change X / Y", "%d / %d", x - x0, y - y0);
                telemetry.addData("Peak displacement / turn", "%.3f in / %.2f deg", peak, peakTurn);
                telemetry.addLine("A or stop and re-init for another sample");
                panels.addData("Sample", frozen ? "HELD - stop and re-init to repeat" : "LIVE");
                panels.addData("Seconds", seconds);
                panels.addData("Forward in", c*dx + s*dy);
                panels.addData("Left in", -s*dx + c*dy);
                panels.addData("CCW degrees", turn);
                panels.addData("X ticks", x - x0);
                panels.addData("Y ticks", y - y0);
                panels.addData("Peak inches", peak);
                panels.addData("Peak degrees", peakTurn);
                panels.update();
                if (!frozen) telemetry.update();
            }
            if (frozen && start != null) {
                // Retry if the final frame was throttled by Driver Station telemetry.
                telemetry.update();
            }
            held = pressed;
            sleep(10);
        }
    }
}
