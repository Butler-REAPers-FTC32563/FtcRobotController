package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector.HiveCellState;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//todo make a timer work in auto as an if statement so if auto time is ending go park
@TeleOp
public class MecanumRobotOrientedOpMode extends OpMode {

    // tuning numbers go here

    // motor free speed in rpm
    private static final double MAX_RPM = 312;
    private static final double SHOOTER_TEST_POWER = 1.0;
    private static final double SCOOP_START_POSITION = 0.3;
    private static final double SCOOP_ALT_POSITION = 0.82;

    private static final double SLOW_TURN_INPUT = 0.10;

    MecanumRobotDrive drive = new MecanumRobotDrive();

    // odometry pods, same Pinpoint the autos use
    private GoBildaPinpointDriver pinpoint;

    // joystick and intake inputs
    double forward, strafe, rotate, intake;

    protected void applyDrive() {
        drive.drive(forward, strafe, rotate);
    }

    // intake on/off, toggled with B
    boolean intakeOn;

    private Servo scoopServo;
    private double scoopTargetPosition;

    private HiveDetector hiveDetector;

    @Override
    public void init() {
        hiveDetector = new HiveDetector(hardwareMap, telemetry);

        drive.init(hardwareMap);

        scoopServo = hardwareMap.get(Servo.class, "scoop_servo");
        scoopTargetPosition = SCOOP_START_POSITION;
        scoopServo.setPosition(scoopTargetPosition);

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
    }

    @Override
    public void start() {
        // Limelight only returns results after start()
        hiveDetector.start();
    }

    @Override
    public void stop() {
        // Release the Limelight's polling thread. start() recreates it on the next run.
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

        // B toggles the intake
        if (gamepad1.bWasReleased()) {
            intakeOn = !intakeOn;
        }
        intake = intakeOn ? 0.75 : 0;

        if (gamepad1.yWasPressed()) {
            scoopTargetPosition = scoopTargetPosition == SCOOP_START_POSITION
                    ? SCOOP_ALT_POSITION : SCOOP_START_POSITION;
            scoopServo.setPosition(scoopTargetPosition);
        }

        applyDrive();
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
        telemetry.addData("Scoop Y (gamepad 1)", gamepad1.y);
        telemetry.addData("Scoop target", "%.2f", scoopTargetPosition);
        telemetry.addData("Scoop position (commanded)", "%.2f", scoopServo.getPosition());
        telemetry.addData("Hive", cellState);

        hiveDetector.addAprilTagTelemetry(telemetry);

        telemetry.update();
    }

}
