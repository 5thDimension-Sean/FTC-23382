package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.subsystem.TurretTravel;
import org.firstinspires.ftc.teamcode.pedro.subsystem.turret;

@TeleOp(name = "Turret Calibration", group = "Tuners")
public class TurretCalibration extends LinearOpMode {
    // Work in thousandths of servo travel so each tap changes the displayed digit.
    private static final int CENTER = (int) Math.round(1000 * TurretTravel.CENTER);
    private static final int MAX_TRIMMED_TRAVEL = 300;
    private static final int REAR_PRESET = (int) Math.round(1000 * TurretTravel.servoPosition(-180));
    private static final int REAR_MAX = (int) Math.floor(1000 * TurretTravel.servoPosition(-TurretTravel.LIMIT));
    private static final int REAR_MIN = (int) Math.ceil(1000 * TurretTravel.servoPosition(-160));

    @Override
    public void runOpMode() throws InterruptedException {
        turret rotation = new turret();
        rotation.initRotation(hardwareMap);
        telemetry.addLine("PLAY centers the turret. Keep the rotation path clear.");
        telemetry.addLine("Gamepad 1: A center, B right, X left");
        telemetry.addLine("D-pad down: clockwise 180 degrees. Check cable clearance.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        int position = CENTER;
        int left = -1;
        int right = -1;
        int rear = -1;
        boolean rearMode = false;
        String status = "Select a preset, align with the chassis, then press Y.";
        rotation.turretServo.setPosition(CENTER / 1000.0);
        while (opModeIsActive()) {
            int previous = position;
            if (gamepad1.aWasPressed()) {
                rearMode = false;
                position = CENTER;
            } else if (gamepad1.bWasPressed()) {
                rearMode = false;
                position = (int) Math.round(1000 * TurretTravel.RIGHT_90);
            } else if (gamepad1.xWasPressed()) {
                rearMode = false;
                position = (int) Math.round(1000 * TurretTravel.LEFT_90);
            } else if (gamepad1.dpadDownWasPressed()) {
                rearMode = true;
                position = REAR_PRESET;
            } else if (gamepad1.dpadLeftWasPressed()) {
                position = Math.max(rearMode ? REAR_MIN : CENTER - MAX_TRIMMED_TRAVEL, position - 1);
            } else if (gamepad1.dpadRightWasPressed()) {
                position = Math.min(rearMode ? REAR_MAX : CENTER + MAX_TRIMMED_TRAVEL, position + 1);
            }
            if (position != previous) {
                rotation.turretServo.setPosition(position / 1000.0);
                status = rearMode ? "Align straight back, then press Y." : "Align at 90 degrees, then press Y.";
            }
            if (gamepad1.yWasPressed() && position == previous) {
                if (rearMode) {
                    rear = position;
                    status = "Clockwise 180 recorded";
                    RobotLog.ii("TurretCalibration", "%s at %.3f", status, rear / 1000.0);
                } else if (Math.abs(position - CENTER) < 100) {
                    status = "Too close to center. Align at 90 degrees first.";
                } else {
                    if (position < CENTER) left = position;
                    else right = position;
                    status = position < CENTER ? "Left recorded" : "Right recorded";
                    RobotLog.ii("TurretCalibration", "%s at %.3f", status, position / 1000.0);
                }
            }

            telemetry.addData("Servo command", "%.3f", position / 1000.0);
            telemetry.addLine("G1: A center | B right | X left | Down clockwise 180");
            telemetry.addLine("D-pad left/right: 0.001 per tap | Y record (session only)");
            telemetry.addLine(status);
            if (left >= 0) telemetry.addData("Left 90", "%.3f", left / 1000.0);
            if (right >= 0) telemetry.addData("Right 90", "%.3f", right / 1000.0);
            if (rear >= 0) {
                double quarter = right >= 0 ? right / 1000.0 : TurretTravel.RIGHT_90;
                double half = rear / 1000.0;
                telemetry.addData("Clockwise 180", "%.3f", half);
                telemetry.addData("Flower preview (-161.5 deg)", "%.4f",
                        quarter + (half - quarter) * (161.5 - 90) / 90);
            }
            if (left >= 0 && right >= 0) {
                telemetry.addData("Left deg/unit", "%.2f", 90000.0 / (CENTER - left));
                telemetry.addData("Right deg/unit", "%.2f", 90000.0 / (right - CENTER));
                telemetry.addData("Center", "%.3f", TurretTravel.CENTER);
                telemetry.addLine("Session only. No settings applied.");
            }
            telemetry.update();
            idle();
        }
    }
}
