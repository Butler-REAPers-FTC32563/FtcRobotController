package org.firstinspires.ftc.teamcode;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class MecanumTeleOp extends OpMode {
    private static final double MAX_RPM = 312;
    private static final double SHOOTER_TEST_POWER = 0.50;
    private static final double SLOW_TURN_INPUT = 0.10;
    private static final double SERVO_STEP = 0.04;
    private static final double TURN_TIMEOUT_SECONDS = 4.0;
    private static final double TURN_TOLERANCE_DEG = 3.0;
    // Inches from the inside walls to the odometry tracking point at INIT.
    private static final double START_FROM_LEFT = 9.0;
    private static final double START_FROM_BOTTOM = 9.0;
    private static final double FIELD_CENTER = 72.0;
    private enum Turn { IDLE, HALF_TURN, HIVE }

    private final MecanumRobotDrive drive = new MecanumRobotDrive();
    private final boolean fieldRelative;
    private GoBildaPinpointDriver pinpoint;
    private double cameraServoPos = 0.5;
    private boolean intakeOn;
    private double nextTelemetryTime;
    private Turn turn = Turn.IDLE;
    private double previousYaw;
    private double remainingDegrees;
    private double turnDeadline;
    private double settledSince = Double.NaN;

    protected MecanumTeleOp(boolean fieldRelative) {
        this.fieldRelative = fieldRelative;
    }

    @Override
    public final void init() {
        drive.init(hardwareMap);

        PinpointConfig config = Constants.localizerConfig;
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, config.name.get());
        if (pinpoint != null) {
            // Match the odometry setup used in autonomous.
            pinpoint.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), config.offsetUnits.get());
            if (config.ticksPerUnit.get().isPresent()) {
                pinpoint.setEncoderResolution(
                        config.ticksPerUnit.get().getAsDouble(), config.encoderResolutionUnit.get());
            } else {
                pinpoint.setEncoderResolution(config.podType.get());
            }
            pinpoint.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
            if (fieldRelative) pinpoint.resetPosAndIMU();
        }

        drive.setMaxRPM(MAX_RPM);
        drive.setIntakeServoDirection(Intake.LEFT_SERVO_DIRECTION);
        drive.setCameraServoPos(cameraServoPos);
    }

    @Override
    public final void start() {
        if (fieldRelative) drive.resetDriveYaw();
    }

    @Override
    public final void stop() {
        turn = Turn.IDLE;
        drive.stopAll();
    }

    private boolean pinpointReady() {
        return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    // Pinpoint starts at zero with +X upfield, +Y left, and positive yaw counterclockwise.
    private double hiveTurnDegrees() {
        if (!pinpointReady()) return Double.NaN;
        double forward = FIELD_CENTER - START_FROM_BOTTOM - pinpoint.getPosX(DistanceUnit.INCH);
        double right = FIELD_CENTER - START_FROM_LEFT + pinpoint.getPosY(DistanceUnit.INCH);
        if (Math.hypot(forward, right) < 1.0) return Double.NaN;
        double heading = pinpoint.getHeading(AngleUnit.RADIANS);
        return Math.toDegrees(AngleUnit.normalizeRadians(heading + Math.atan2(right, forward)));
    }

    private double fieldRotation(double manual, double yaw, double now) {
        boolean flip = gamepad1.xWasPressed();
        boolean aim = gamepad1.yWasPressed();
        if (gamepad1.left_bumper || gamepad1.right_bumper || Math.abs(manual) > 0.1
                || !Double.isFinite(yaw)) {
            turn = Turn.IDLE;
            return manual;
        }
        if (flip) {
            turn = turn == Turn.HALF_TURN ? Turn.IDLE : Turn.HALF_TURN;
            previousYaw = yaw;
            remainingDegrees = 180;
            turnDeadline = now + TURN_TIMEOUT_SECONDS;
            settledSince = Double.NaN;
        } else if (aim) {
            turn = turn == Turn.HIVE ? Turn.IDLE : Turn.HIVE;
        }
        if (turn == Turn.HALF_TURN && now >= turnDeadline) {
            turn = Turn.IDLE;
        }
        if (turn == Turn.IDLE) return manual;

        if (turn == Turn.HIVE) {
            remainingDegrees = hiveTurnDegrees();
            if (!Double.isFinite(remainingDegrees)) {
                turn = Turn.IDLE;
                return manual;
            }
        } else {
            // Clockwise drive input decreases IMU yaw. Wrap each step across +/- pi.
            remainingDegrees += Math.toDegrees(AngleUnit.normalizeRadians(yaw - previousYaw));
            previousYaw = yaw;
        }
        if (Math.abs(remainingDegrees) <= TURN_TOLERANCE_DEG) {
            // Stay locked while aligned so translation can trigger a new correction.
            if (turn == Turn.HIVE) return 0;
            if (Double.isNaN(settledSince)) settledSince = now;
            if (now - settledSince >= 0.15) turn = Turn.IDLE;
            return 0;
        }
        settledSince = Double.NaN;
        double speed = Math.min(0.8, Math.max(SLOW_TURN_INPUT, Math.abs(remainingDegrees) * 0.015));
        return Math.copySign(speed, remainingDegrees);
    }

    @Override
    public final void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        // Held bumpers override stick rotation for fine aiming. Both cancel.
        if (gamepad1.left_bumper || gamepad1.right_bumper) {
            double leftTurn = gamepad1.left_bumper ? SLOW_TURN_INPUT : 0.0;
            double rightTurn = gamepad1.right_bumper ? SLOW_TURN_INPUT : 0.0;
            rotate = rightTurn - leftTurn;
        }

        if (gamepad1.bWasReleased()) {
            intakeOn = !intakeOn;
        }

        if (gamepad1.dpadUpWasPressed()) {
            cameraServoPos = Math.min(1.0, cameraServoPos + SERVO_STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            cameraServoPos = Math.max(0.0, cameraServoPos - SERVO_STEP);
        }
        drive.setCameraServoPos(cameraServoPos);

        double now = getRuntime();
        double yaw = fieldRelative ? drive.driveYawRadians() : 0;
        if (fieldRelative) {
            if (pinpoint != null) pinpoint.update();
            rotate = fieldRotation(rotate, yaw, now);
            if (Double.isFinite(yaw)) {
                drive.driveFieldRelative(forward, strafe, rotate, yaw);
            } else {
                drive.drive(0, 0, 0);
            }
        } else {
            drive.drive(forward, strafe, rotate);
        }
        drive.setIntake(intakeOn ? 1.0 : 0.0);

        if (drive.hasShooter()) {
            drive.setShooterPower(gamepad1.a ? SHOOTER_TEST_POWER : 0.0);
        }

        // Only poll display sensors when the Driver Station can receive another update.
        if (now < nextTelemetryTime) return;
        nextTelemetryTime = now + telemetry.getMsTransmissionInterval() / 1000.0;

        if (drive.hasShooter()) {
            telemetry.addData("Shooter Position", "%d ticks", drive.shooterPositionTicks());
        } else {
            telemetry.addData("Shooter Position", "Configure shooter_motor");
        }

        telemetry.addData("Forward", forward);
        telemetry.addData("Strafe", strafe);
        telemetry.addData("Rotate", rotate);
        if (fieldRelative) {
            telemetry.addData("Drive IMU heading", "%.1f deg", Math.toDegrees(yaw));
            telemetry.addData("180 turn (X)", turn == Turn.HALF_TURN ? "Turning" : "Idle");
            telemetry.addData("Hive lock (Y)", !pinpointReady() ? "Pinpoint unavailable"
                    : turn == Turn.HIVE ? "ON" : "OFF");
        }
        telemetry.addData("FrontLeft RPM", drive.frontLeftRPM());
        telemetry.addData("FrontRight RPM", drive.frontRightRPM());
        telemetry.addData("BackLeft RPM", drive.backLeftRPM());
        telemetry.addData("BackRight RPM", drive.backRightRPM());
        if (pinpoint != null) {
            if (!fieldRelative) pinpoint.update();
            telemetry.addData("OdoPod X", "%d ticks", pinpoint.getEncoderX());
            telemetry.addData("OdoPod Y", "%d ticks", pinpoint.getEncoderY());
            telemetry.addData("Odo X", "%.2f in", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Odo Y", "%.2f in", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("Odo Heading", "%.1f deg", pinpoint.getHeading(AngleUnit.DEGREES));
        } else {
            telemetry.addData("Odometry", "Pinpoint unavailable");
        }
        telemetry.addData("IntakeOn", intakeOn);
        telemetry.addData("CameraServoPos", drive.cameraServoPos());
        telemetry.addData("IntakeServoLeftPower", drive.intakeServoLeftPower());
        telemetry.addData("IntakeServoRightPower", drive.intakeServoRightPower());
        telemetry.update();
    }
}
