package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

/** Reads a fresh MegaTag2 position with the robot and camera held still. */
public final class MegaTagPositionReset {
    private static final double FIELD_CENTER_IN = 72;
    private static final long FRAME_WAIT_MS = 350;

    private final Limelight3A limelight;
    private volatile String lastDiagnostic = "No pose attempt yet";

    public MegaTagPositionReset(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public String lastDiagnostic() {
        return lastDiagnostic;
    }

    // The SDK's orientation request is blocking. Call this on a worker thread.
    public Pose measure(double pedroHeading, double turretAngleDegrees) throws InterruptedException {
        double cameraFrameHeading = pedroHeading + Math.toRadians(turretAngleDegrees);
        if (!limelight.updateRobotOrientation(Math.toDegrees(cameraFrameHeading) + 90)) {
            lastDiagnostic = "Limelight rejected or timed out sending yaw";
            return null;
        }

        LLResult previous = limelight.getLatestResult();
        double timestamp = previous == null ? 0 : previous.getTimestamp();
        LimelightFrames frames = new LimelightFrames();
        boolean sawFreshFrame = false;
        String poseIssue = null;
        long deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(FRAME_WAIT_MS);
        while (System.nanoTime() < deadline) {
            LLResult result = frames.freshFrame(limelight);
            if (result != null && result.getTimestamp() > timestamp) {
                sawFreshFrame = true;
                if (result.isValid() && !result.getFiducialResults().isEmpty()) {
                    int tagCount = result.getFiducialResults().size();
                    int tagId = result.getFiducialResults().get(0).getFiducialId();
                    // The SDK's generic botpose tag count is separate from the MegaTag2 pose.
                    Position position = result.getBotpose_MT2().getPosition().toUnit(DistanceUnit.INCH);
                    if (!Double.isFinite(position.x) || !Double.isFinite(position.y) || !Double.isFinite(position.z)
                            || (position.x == 0 && position.y == 0 && position.z == 0)) {
                        poseIssue = String.format(Locale.US, "Tag %d visible (%d), no MT2 field pose (map tags %d)",
                                tagId, tagCount, result.getBotposeTagCount());
                    } else {
                        Pose corrected = chassisPose(position, pedroHeading, cameraFrameHeading,
                                Constants.TURRET_PIVOT_FORWARD_IN, Constants.TURRET_PIVOT_LEFT_IN);
                        if (Math.abs(position.z) <= 12
                                && Math.abs(corrected.x() - FIELD_CENTER_IN) <= FIELD_CENTER_IN
                                && Math.abs(corrected.y() - FIELD_CENTER_IN) <= FIELD_CENTER_IN) {
                            lastDiagnostic = String.format(Locale.US, "Tag %d visible (%d), MT2 pose accepted",
                                    tagId, tagCount);
                            return corrected;
                        }
                        poseIssue = String.format(Locale.US, "Tag %d: pose outside limits (%.1f, %.1f, %.1f in)",
                                tagId, corrected.x(), corrected.y(), position.z);
                    }
                }
            }
            Thread.sleep(10);
        }
        lastDiagnostic = poseIssue != null ? poseIssue
                : sawFreshFrame ? "Fresh camera frames, no valid AprilTag" : "No fresh frame from pipeline 0";
        return null;
    }

    static Pose chassisPose(Position position, double chassisHeading, double cameraFrameHeading,
                            double pivotForward, double pivotLeft) {
        // The centered camera calibration makes MegaTag2 see the chassis frame rotated around the turret axis.
        Pose rotatedChassis = new Pose(position.y + FIELD_CENTER_IN, FIELD_CENTER_IN - position.x,
                cameraFrameHeading);
        Pose fieldPivot = rotatedChassis.compose(new Pose(pivotForward, pivotLeft));
        return fieldPivot.withHeading(chassisHeading).compose(new Pose(-pivotForward, -pivotLeft));
    }
}
