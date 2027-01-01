package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

final class AprilTagLimelight {
    // Match the AprilTag pipeline and frame age limit used by HiveDetector.
    private static final int APRILTAG_PIPELINE = 2;
    private static final long MAX_TAG_RESULT_AGE_MS = 250;

    private Limelight3A limelight;
    private Telemetry telemetry;

    void init(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight == null) {
            // The hive OpModes use this spelling in the robot configuration.
            limelight = hardwareMap.get(Limelight3A.class, "limeLight");
        }
        if (!limelight.pipelineSwitch(APRILTAG_PIPELINE)) {
            telemetry.addData("Limelight", "Failed to select AprilTag pipeline %d", APRILTAG_PIPELINE);
        }
        limelight.start();
    }

    /** Returns the requested tag's FTC bearing in degrees, or NaN without a usable target. */
    double getBearingDegrees(int id) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_TAG_RESULT_AGE_MS
                || result.getPipelineIndex() != APRILTAG_PIPELINE) {
            return Double.NaN;
        }

        for (FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == id && Double.isFinite(tag.getTargetXDegrees())) {
                double tx = tag.getTargetXDegrees();
                telemetry.addData("Tag ID", id);
                telemetry.addData("TX/TY", "%.1f / %.1f deg", tx, tag.getTargetYDegrees());
                // Limelight TX is positive right. Both controllers expect positive left.
                return -tx;
            }
        }
        return Double.NaN;
    }

    void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
