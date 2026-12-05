package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector.HiveCellState;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//todo make a timer work in auto as an if statement so if auto time is ending go park
@TeleOp
public class MecanumRobotOrientedOpMode extends OpMode {

    // tuning numbers go here

    // motor free speed in rpm
    private static final double MAX_RPM = 312;
    private static final double SHOOTER_TEST_POWER = 0.15;

    private static final double SLOW_TURN_INPUT = 0.10;

    // camera servo change per dpad press
    private static final double SERVO_STEP = 0.04;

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

    // intake on/off, toggled with B
    boolean intakeOn;

    private HiveDetector hiveDetector;

    @Override
    public void init() {
        hiveDetector = new HiveDetector(hardwareMap, telemetry);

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
        drive.setIntakeServoDirection(Intake.LEFT_SERVO_DIRECTION);
        drive.setCameraServoPos(cameraServoPos);
    }

    @Override
    public void start() {
        // Limelight only returns results after start()
        hiveDetector.start();
    }

    @Override
    public void stop() {
        // The SDK already zeroes motors on a Driver Station STOP. This is about
        // releasing the Limelight's polling thread and leaving the light off for
        // the next run — start() recreates the poller when the opmode is reused.
        if (hiveDetector != null) {
            hiveDetector.stop();
        }
        drive.stopAll();
    }

    @Override
    public void loop() {
        // read the tags first so the rest of loop() uses this frame's values
        HiveCellState cellState = hiveDetector.update(telemetry);

        // refresh the odometry pods for this frame
        pinpoint.update();

        // standard stick layout: left = forward/back + strafe, right = rotate
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // Held bumpers override stick rotation for fine aiming. Both cancel.
        if (gamepad1.left_bumper || gamepad1.right_bumper) {
            double leftTurn = gamepad1.left_bumper ? SLOW_TURN_INPUT : 0.0;
            double rightTurn = gamepad1.right_bumper ? SLOW_TURN_INPUT : 0.0;
            rotate = rightTurn - leftTurn;
        }

        // B toggles the intake, servos follow
        if (gamepad1.bWasReleased()) {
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
        drive.setTestLightPos(lightPosFor(cellState));

        drive.setCameraServoPos(cameraServoPos);

        drive.drive(forward, strafe, rotate);
        drive.setIntake(intake);

        if (drive.hasShooter()) {
            drive.setShooterPower(gamepad1.a ? SHOOTER_TEST_POWER : 0.0);
            telemetry.addData("Shooter Position", "%d ticks", drive.shooterPositionTicks());
        } else {
            telemetry.addData("Shooter Position", "Configure shooter_motor");
        }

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

        hiveDetector.addAprilTagTelemetry(telemetry);

        telemetry.update();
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

}
