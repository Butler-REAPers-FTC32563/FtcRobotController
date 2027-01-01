package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public final class HiveDetector {
    private static final int APRILTAG_PIPELINE = 2;
    private static final long MAX_TAG_RESULT_AGE_MS = 250;
    // FTC SDK AprilTagGameDatabase.getBioBuzzCluster: horizontal offsets from cell center.
    private static final double[] TAG_X_INCHES = {-6.5, -2.75, 2.75, 6.5};

    // field-measured: up reads <= 20 deg, down reads > 55 deg; split the difference
    private static final double CELL_UP_CUTOFF_DEGREES = 37.5;

    // roll a hive tag reads when its cell is right side up. the tags on the
    // hive are not all mounted the same way, so measure it on the field: put a
    // cell you know is up in front of the camera, read HiveRoll in telemetry,
    // and put that number here. 0 = tags read 0 when up, which may be wrong.
    private static final double HIVE_ROLL_WHEN_UP = 0;

    // up, down, or unknown while there is no hive tag to look at
    public enum HiveCellState {
        UP,
        DOWN,
        UNKNOWN
    }

    private final Limelight3A limelight3A;

    // Consecutive tag IDs, left to right on the BIOBUZZ AprilTag production stickers.
    private enum HiveCell {
        RED_SCORING("Red Scoring", 30, 31, 32, 33),
        RED_AUDIENCE("Red Audience", 34, 35, 36, 37),
        BLUE_AUDIENCE("Blue Audience", 38, 39, 40, 41),
        BLUE_SCORING("Blue Scoring", 42, 43, 44, 45);

        private final int[] tagIds;
        private final String label;

        HiveCell(String name, int... tagIds) {
            this.tagIds = tagIds;
            this.label = name + " " + Arrays.toString(tagIds);
        }
    }

    private List<FiducialResult> targetTags = Collections.emptyList();
    private HiveCell targetHiveCell;
    private double targetXDegrees = Double.NaN;
    // roll of a tag on the selected cell, used to tell whether the cell is up
    private double hiveRoll = Double.NaN;
    // tag the roll came from, -1 if the last frame had none
    private int hiveTagId = -1;

    public HiveDetector(HardwareMap hardwareMap, Telemetry telemetry) {
        Limelight3A device = hardwareMap.tryGet(Limelight3A.class, "limeLight");
        limelight3A = device != null ? device : hardwareMap.get(Limelight3A.class, "limelight");
        if (!limelight3A.pipelineSwitch(APRILTAG_PIPELINE)) {
            telemetry.log().add("Limelight failed to switch to AprilTag pipeline %d", APRILTAG_PIPELINE);
            telemetry.update();
        }
    }

    public void start() {
        limelight3A.start();
    }

    public void stop() {
        limelight3A.stop();
    }

    public double latestFrameTimestamp() {
        LLResult result = limelight3A.getLatestResult();
        return result == null ? Double.NEGATIVE_INFINITY : result.getTimestamp();
    }

    public HiveCellState update(Telemetry telemetry) {
        return update(telemetry, Double.NEGATIVE_INFINITY);
    }

    public HiveCellState update(Telemetry telemetry, double afterTimestamp) {
        updateAprilTagState(telemetry, afterTimestamp, null);
        return classifyCell();
    }

    /** Keep tracking the selected cell while visible. Return NaN if this frame has no hive. */
    public double updateBearingDegrees(Telemetry telemetry, boolean tracking) {
        updateAprilTagState(telemetry, Double.NEGATIVE_INFINITY, tracking ? targetHiveCell : null);
        addAprilTagTelemetry(telemetry);
        // Limelight TX is positive right. FTC bearing is positive left.
        return -targetXDegrees;
    }

    // reads this frame's tags and updates the selected hive cell
    private void updateAprilTagState(Telemetry telemetry, double afterTimestamp, HiveCell preferred) {
        targetHiveCell = null;
        targetXDegrees = Double.NaN;
        hiveTagId = -1;
        hiveRoll = Double.NaN;
        targetTags = Collections.emptyList();
        LLResult tagResult = limelight3A.getLatestResult();
        if (tagResult == null) {
            telemetry.addData("Limelight", "no result");
            return;
        }
        long resultAgeMs = tagResult.getStaleness();
        if (resultAgeMs > MAX_TAG_RESULT_AGE_MS) {
            telemetry.addData("Limelight", "stale result (%d ms)", resultAgeMs);
            return;
        }
        int pipeline = tagResult.getPipelineIndex();
        if (pipeline != APRILTAG_PIPELINE) {
            telemetry.addData("Limelight", "pipeline %d, expected %d", pipeline, APRILTAG_PIPELINE);
            return;
        }
        if (!tagResult.isValid()) {
            telemetry.addData("Limelight", "no valid result");
            return;
        }

        if (tagResult.getTimestamp() <= afterTimestamp) {
            telemetry.addData("Limelight", "waiting for next frame");
            return;
        }

        List<FiducialResult> detections = tagResult.getFiducialResults();
        if (detections.isEmpty()) {
            telemetry.addData("Limelight", "no tags in view");
            return;
        }
        updateHiveTarget(detections, preferred);
    }

    public void addAprilTagTelemetry(Telemetry telemetry) {
        if (targetHiveCell == null) {
            telemetry.addData("HiveTarget", "none (no usable hive tag)");
            return;
        }
        telemetry.addData("HiveTarget", targetHiveCell.label);
        telemetry.addData("Hive center TX", "%.1f deg", targetXDegrees);
        telemetry.addData("HiveRoll", "%.1f deg (tag %d)", hiveRoll, hiveTagId);
        for (FiducialResult tag : targetTags) {
            String prefix = "Tag " + tag.getFiducialId() + " ";
            telemetry.addData(prefix + "Roll(pose)", "%.1f deg",
                    tag.getTargetPoseCameraSpace()
                            .getOrientation()
                            .getRoll(AngleUnit.DEGREES));
            telemetry.addData(prefix + "TX/TY", "%.1f / %.1f deg",
                    tag.getTargetXDegrees(), tag.getTargetYDegrees());
        }
    }

    private void updateHiveTarget(List<FiducialResult> detections, HiveCell preferred) {
        double closestDistanceSquared = Double.POSITIVE_INFINITY;
        for (HiveCell cell : HiveCell.values()) {
            List<FiducialResult> cellTags = findCellTags(cell, detections);
            if (cellTags.isEmpty()) {
                continue;
            }

            // A single tag supplies its own position. With more tags, use
            // the widest visible span to project the center of the row.
            FiducialResult first = cellTags.get(0);
            double centerX = first.getTargetXDegrees();
            double centerY = first.getTargetYDegrees();
            if (cellTags.size() > 1) {
                FiducialResult last = cellTags.get(cellTags.size() - 1);
                double left = TAG_X_INCHES[first.getFiducialId() - cell.tagIds[0]];
                double right = TAG_X_INCHES[last.getFiducialId() - cell.tagIds[0]];
                double fraction = -left / (right - left);
                centerX += fraction * (last.getTargetXDegrees() - centerX);
                centerY += fraction * (last.getTargetYDegrees() - centerY);
            }
            double distanceSquared = centerX * centerX + centerY * centerY;
            if (cell == preferred || distanceSquared < closestDistanceSquared) {
                closestDistanceSquared = distanceSquared;
                targetHiveCell = cell;
                targetXDegrees = centerX;
                targetTags = cellTags;
                if (cell == preferred) {
                    break;
                }
            }
        }

        if (targetTags.isEmpty()) {
            return;
        }
        FiducialResult rollTag = targetTags.get(0);
        for (FiducialResult tag : targetTags) {
            if (tag.getTargetArea() > rollTag.getTargetArea()) {
                rollTag = tag;
            }
        }
        hiveTagId = rollTag.getFiducialId();
        hiveRoll = rollTag.getTargetPoseCameraSpace().getOrientation().getRoll(AngleUnit.DEGREES);
    }

    // Collect at most one detection per ID in printed order for the center estimate.
    private static List<FiducialResult> findCellTags(HiveCell cell, List<FiducialResult> detections) {
        List<FiducialResult> cellTags = new ArrayList<>(cell.tagIds.length);
        for (int tagId : cell.tagIds) {
            FiducialResult tag = findTagWithOffsets(tagId, detections);
            if (tag != null) {
                cellTags.add(tag);
            }
        }
        return cellTags;
    }

    private static FiducialResult findTagWithOffsets(int tagId, List<FiducialResult> detections) {
        for (FiducialResult tag : detections) {
            if (tag.getFiducialId() == tagId
                    && Double.isFinite(tag.getTargetXDegrees())
                    && Double.isFinite(tag.getTargetYDegrees())) {
                return tag;
            }
        }
        return null;
    }

    private HiveCellState classifyCell() {
        if (hiveTagId < 0 || !Double.isFinite(hiveRoll)) {
            return HiveCellState.UNKNOWN;
        }
        double roll = Math.abs(AngleUnit.normalizeDegrees(hiveRoll - HIVE_ROLL_WHEN_UP));
        return roll < CELL_UP_CUTOFF_DEGREES ? HiveCellState.UP : HiveCellState.DOWN;
    }
}
