package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Collections;
import java.util.List;


//todo make a timer work in auto as an if statement so if auto time is ending go park
@TeleOp
public class MecanumRobotOrientedOpMode extends OpMode {

    // tuning numbers go here

    // half the motor free speed in rpm
    private static final double MAX_RPM = 156;

    // intake servo direction, right gets set opposite left
    private static final DcMotorSimple.Direction INTAKE_SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // camera servo change per dpad press
    private static final double SERVO_STEP = 0.04;

    private static final int APRILTAG_PIPELINE = 2;
    private static final long MAX_TAG_RESULT_AGE_MS = 250;

    // BIOBUZZ manual Figure 9-15: left-to-right tag offsets from the row center
    private static final double[] TAG_OFFSETS_INCHES = {-6.5, -2.75, 2.75, 6.5};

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

    // whether the cell we are looking at can be scored, unknown until a hive
    // tag is in view
    private HiveCellState cellState = HiveCellState.UNKNOWN;

    // Tags from the accepted result, reused by telemetry
    private List<LLResultTypes.FiducialResult> tagFiducials = Collections.emptyList();

    // BIOBUZZ manual Figure 9-17: tag order in the top-down field view
    private enum HiveCell {
        RED_SCORING(33, 32, 31, 30),
        BLUE_SCORING(45, 44, 43, 42),
        RED_AUDIENCE(34, 35, 36, 37),
        BLUE_AUDIENCE(38, 39, 40, 41);

        private final int[] tagIds;

        HiveCell(int... tagIds) {
            this.tagIds = tagIds;
        }
    }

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
        tagFiducials = Collections.emptyList();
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

        tagFiducials = tagResult.getFiducialResults();
        if (tagFiducials.isEmpty()) {
            telemetry.addData("Limelight", "no tags in view");
        }
        updateHiveTarget();
    }

    // prints the tags this frame read
    private void addAprilTagTelemetry() {
        for (LLResultTypes.FiducialResult tag : tagFiducials) {
            String prefix = "Tag " + tag.getFiducialId() + " ";
            telemetry.addData(prefix + "Roll(pose)", "%.1f deg",
                    tag.getTargetPoseCameraSpace()
                            .getOrientation()
                            .getRoll(AngleUnit.DEGREES));
            telemetry.addData(prefix + "TX/TY", "%.1f / %.1f deg",
                    tag.getTargetXDegrees(), tag.getTargetYDegrees());
        }

        telemetry.addData("HiveTarget", targetHiveCell == null ? "none" : targetHiveCell);
        if (Double.isNaN(hiveRoll)) {
            telemetry.addData("HiveRoll", "no hive tag in view");
        } else {
            telemetry.addData("HiveRoll", "%.1f deg (tag %d)", hiveRoll, hiveTagId);
        }
    }

    // Select the cell with the estimated tag-row center nearest the crosshair.
    private void updateHiveTarget() {
        LLResultTypes.FiducialResult rollTag = null;
        double closestDistanceSquared = Double.POSITIVE_INFINITY;
        for (HiveCell cell : HiveCell.values()) {
            LLResultTypes.FiducialResult firstTag = null;
            LLResultTypes.FiducialResult lastTag = null;
            LLResultTypes.FiducialResult largestTag = null;
            int firstIndex = -1;
            int lastIndex = -1;
            for (int index = 0; index < cell.tagIds.length; index++) {
                LLResultTypes.FiducialResult tag = findTagWithOffsets(cell.tagIds[index]);
                if (tag == null) {
                    continue;
                }
                if (firstTag == null) {
                    firstTag = tag;
                    firstIndex = index;
                }
                lastTag = tag;
                lastIndex = index;
                if (largestTag == null || tag.getTargetArea() > largestTag.getTargetArea()) {
                    largestTag = tag;
                }
            }
            if (firstTag == null) {
                continue;
            }

            // Estimate the center from the widest visible span. With only one
            // tag, use its position as the estimate for that cell.
            double firstOffset = TAG_OFFSETS_INCHES[firstIndex];
            double lastOffset = TAG_OFFSETS_INCHES[lastIndex];
            double centerFraction = firstIndex == lastIndex ? 0
                    : -firstOffset / (lastOffset - firstOffset);
            double centerX = firstTag.getTargetXDegrees()
                    + centerFraction * (lastTag.getTargetXDegrees() - firstTag.getTargetXDegrees());
            double centerY = firstTag.getTargetYDegrees()
                    + centerFraction * (lastTag.getTargetYDegrees() - firstTag.getTargetYDegrees());
            double distanceSquared = centerX * centerX + centerY * centerY;
            if (distanceSquared < closestDistanceSquared) {
                closestDistanceSquared = distanceSquared;
                targetHiveCell = cell;
                rollTag = largestTag;
            }
        }

        if (rollTag == null) {
            return;
        }

        hiveTagId = rollTag.getFiducialId();
        hiveRoll = rollTag.getTargetPoseCameraSpace()
                .getOrientation()
                .getRoll(AngleUnit.DEGREES);
    }

    private LLResultTypes.FiducialResult findTagWithOffsets(int tagId) {
        for (LLResultTypes.FiducialResult tag : tagFiducials) {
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
