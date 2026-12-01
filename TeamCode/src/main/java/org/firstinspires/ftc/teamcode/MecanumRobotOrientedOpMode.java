package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;


//todo make a timer work in auto as an if statement so if auto time is ending go park
@TeleOp
public class MecanumRobotOrientedOpMode extends OpMode {

    // tuning numbers go here

    // motor free speed in rpm
    private static final double MAX_RPM = 312;

    // intake servo direction, right gets set opposite left
    private static final DcMotorSimple.Direction INTAKE_SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // camera servo change per dpad press
    private static final double SERVO_STEP = 0.04;

    private static final int APRILTAG_PIPELINE = 2;
    private static final long MAX_TAG_RESULT_AGE_MS = 250;

    // field-measured: up reads <= 20 deg, down reads > 55 deg; split the difference
    private static final double CELL_UP_CUTOFF_DEGREES = 37.5;

    // roll a hive tag reads when its cell is right side up. the tags on the
    // hive are not all mounted the same way, so measure it on the field: put a
    // cell you know is up in front of the camera, read HiveRoll in telemetry,
    // and put that number here. 0 = tags read 0 when up, which may be wrong.
    private static final double HIVE_ROLL_WHEN_UP = 0;

    // goBILDA light colors as servo positions, off the goBILDA chart
    private static final double LIGHT_OFF_POS = 0.0;
    private static final double LIGHT_RED_POS = 0.350;
    private static final double LIGHT_GREEN_POS = 0.5;

    MecanumRobotDrive drive = new MecanumRobotDrive();

    // odometry pods, same Pinpoint the autos use
    private GoBildaPinpointDriver pinpoint;

    // joystick and intake inputs
    double forward, strafe, rotate, intake;

    // camera servo pos 0 to 1
    private double cameraServoPos = 0.5;

    // intake on/off, toggled with A
    boolean intakeOn;

    // A cell needs at least three of its four tags in printed order.
    private HiveCellState cellState = HiveCellState.UNKNOWN;

    // Left to right on the BIOBUZZ AprilTag production stickers.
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
    // roll of a tag on the selected cell, used to tell whether the cell is up
    private double hiveRoll = Double.NaN;
    // tag the roll came from, -1 if the last frame had none
    private int hiveTagId = -1;

    public Limelight3A limelight3A;

    @Override
    public void init() {
        // setup limelight and pipeline
        limelight3A = hardwareMap.get(Limelight3A.class, "limeLight");
        if (!limelight3A.pipelineSwitch(APRILTAG_PIPELINE)) {
            telemetry.log().add("Limelight failed to switch to AprilTag pipeline %d", APRILTAG_PIPELINE);
            telemetry.update();
        }

        drive.init(hardwareMap);

        // set the pods up the same way the autos do, so the numbers match
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        pinpoint.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),
                Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get());
        if (Constants.localizerConfig.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(
                    Constants.localizerConfig.ticksPerUnit.get().getAsDouble(),
                    Constants.localizerConfig.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        }
        pinpoint.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get());

        drive.setMaxRPM(MAX_RPM);
        drive.setIntakeServoDirection(INTAKE_SERVO_DIRECTION);
        drive.setCameraServoPos(cameraServoPos);
    }

    @Override
    public void start() {
        // Limelight only returns results after start()
        limelight3A.start();
    }

    @Override
    public void stop() {
        // The SDK already zeroes motors on a Driver Station STOP. This is about
        // releasing the Limelight's polling thread and leaving the light off for
        // the next run — start() recreates the poller when the opmode is reused.
        if (limelight3A != null) {
            limelight3A.stop();
        }
        drive.stopAll();
    }

    @Override
    public void loop() {
        // read the tags first so the rest of loop() uses this frame's values
        updateAprilTagState();

        // refresh the odometry pods for this frame
        pinpoint.update();

        // standard stick layout: left = forward/back + strafe, right = rotate
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // A toggles the intake, servos follow
        if (gamepad1.aWasReleased()) {
            intakeOn = !intakeOn;
        }
        intake = intakeOn ? 1 : 0;

        // dpad moves the camera servo, kept in 0 to 1
        if (gamepad1.dpadUpWasPressed()) {
            cameraServoPos = Math.min(1.0, cameraServoPos + SERVO_STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            cameraServoPos = Math.max(0.0, cameraServoPos - SERVO_STEP);
        }

        // light: green while the cell is up, red while it is down, off when we
        // cannot tell
        updateCellState();
        drive.setTestLightPos(lightPosFor(cellState));

        drive.setCameraServoPos(cameraServoPos);

        drive.drive(forward, strafe, rotate);
        drive.setIntake(intake);

        telemetry.addData("Forward", forward);
        telemetry.addData("Strafe", strafe);
        telemetry.addData("Rotate", rotate);
        telemetry.addData("FrontLeft RPM", drive.frontLeftRPM());
        telemetry.addData("FrontRight RPM", drive.frontRightRPM());
        telemetry.addData("BackLeft RPM", drive.backLeftRPM());
        telemetry.addData("BackRight RPM", drive.backRightRPM());
        telemetry.addData("OdoPod X", "%d ticks", pinpoint.getEncoderX());
        telemetry.addData("OdoPod Y", "%d ticks", pinpoint.getEncoderY());
        telemetry.addData("Odo X", "%.2f in", pinpoint.getPosX(DistanceUnit.INCH));
        telemetry.addData("Odo Y", "%.2f in", pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("Odo Heading", "%.1f deg", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("IntakeOn", intakeOn);
        telemetry.addData("CameraServoPos", drive.cameraServoPos());
        telemetry.addData("IntakeServoLeftPower", drive.intakeServoLeftPower());
        telemetry.addData("IntakeServoRightPower", drive.intakeServoRightPower());
        telemetry.addData("Hive", cellState);

        addAprilTagTelemetry();

        telemetry.update();
    }

    // reads this frame's tags and updates the selected hive cell
    private void updateAprilTagState() {
        targetHiveCell = null;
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

        List<FiducialResult> detections = tagResult.getFiducialResults();
        if (detections.isEmpty()) {
            telemetry.addData("Limelight", "no tags in view");
            return;
        }
        updateHiveTarget(detections);
    }

    private void addAprilTagTelemetry() {
        if (targetHiveCell == null) {
            telemetry.addData("HiveTarget", "none (need 3 of 4 tags in order)");
            return;
        }
        telemetry.addData("HiveTarget", targetHiveCell.label);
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

    private void updateHiveTarget(List<FiducialResult> detections) {
        double closestDistanceSquared = Double.POSITIVE_INFINITY;
        for (HiveCell cell : HiveCell.values()) {
            List<FiducialResult> sequence = matchSequence(cell, detections);
            if (sequence.isEmpty()) {
                continue;
            }

            // With three or four tags, either the outer or inner pair still
            // straddles the sticker center at equal distances.
            FiducialResult left = sequence.get(0);
            FiducialResult right = sequence.get(sequence.size() - 1);
            if (left.getFiducialId() != cell.tagIds[0]) {
                right = sequence.get(1);
            } else if (right.getFiducialId() != cell.tagIds[3]) {
                left = sequence.get(1);
            }
            double centerX = (left.getTargetXDegrees() + right.getTargetXDegrees()) / 2;
            double centerY = (left.getTargetYDegrees() + right.getTargetYDegrees()) / 2;
            double distanceSquared = centerX * centerX + centerY * centerY;
            if (distanceSquared < closestDistanceSquared) {
                closestDistanceSquared = distanceSquared;
                targetHiveCell = cell;
                targetTags = sequence;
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

    // Check image positions because Limelight may report the detections in any order.
    private static List<FiducialResult> matchSequence(HiveCell cell, List<FiducialResult> detections) {
        List<FiducialResult> sequence = new ArrayList<>(cell.tagIds.length);
        double previousX = Double.NEGATIVE_INFINITY;
        for (int tagId : cell.tagIds) {
            FiducialResult tag = findTagWithOffsets(tagId, detections);
            if (tag == null) {
                continue;
            }
            if (tag.getTargetXDegrees() <= previousX) {
                return Collections.emptyList();
            }
            sequence.add(tag);
            previousX = tag.getTargetXDegrees();
        }
        return sequence.size() >= 3 ? sequence : Collections.emptyList();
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

    // up, down, or unknown while there is no hive tag to look at
    private enum HiveCellState {
        UP,
        DOWN,
        UNKNOWN
    }

    // green = cell up, red = cell down, off = we do not know
    private static double lightPosFor(HiveCellState state) {
        switch (state) {
            case UP:
                return LIGHT_GREEN_POS;
            case DOWN:
                return LIGHT_RED_POS;
            default:
                return LIGHT_OFF_POS;
        }
    }

    private void updateCellState() {
        if (hiveTagId < 0) {
            cellState = HiveCellState.UNKNOWN;
            return;
        }
        double roll = Math.abs(AngleUnit.normalizeDegrees(hiveRoll - HIVE_ROLL_WHEN_UP));
        cellState = roll < CELL_UP_CUTOFF_DEGREES ? HiveCellState.UP : HiveCellState.DOWN;
    }

}
