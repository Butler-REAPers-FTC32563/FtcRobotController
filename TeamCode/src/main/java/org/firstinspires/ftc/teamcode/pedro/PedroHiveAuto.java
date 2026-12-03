package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector.HiveCellState;

@Autonomous(name = "Pedro Hive Auto", group = "Autonomous")
public class PedroHiveAuto extends LinearOpMode {
    private static final double HIVE_CHECK_TIMEOUT_MS = 750;
    private static final double SHOT_PAUSE_MS = 5000;
    // goBILDA indicator positions using the configured 500–2500 µs range.
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_ORANGE = 0.4;
    private static final double LIGHT_PURPLE = 0.680;

    private HiveDetector hiveDetector;
    private ServoImplEx hiveLight;
    private HiveCellState cellState = HiveCellState.UNKNOWN;

    @Override
    public void runOpMode() {
        hiveDetector = new HiveDetector(hardwareMap, telemetry);
        hardwareMap.get(Servo.class, "camera_servo").setPosition(0.66);
        hiveLight = hardwareMap.get(ServoImplEx.class, "test_light");
        hiveLight.setPwmRange(new PwmControl.PwmRange(500, 2500));
        hiveLight.setPosition(LIGHT_OFF);

        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(CloseHiveToGarden.ROUTINE.startPose);
        follower.update();

        telemetry.addLine("Ready. Start at the CloseHiveToGarden starting pose, facing the hive.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        try {
            hiveDetector.start();
            Scheduler.schedule(buildAuto(follower));
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                PedroAuto.addPathTelemetry(telemetry, follower);
                telemetry.update();
            }
        } finally {
            hiveLight.setPosition(LIGHT_OFF);
            follower.stop();
            hiveDetector.stop();
        }
    }

    private Command buildAuto(Follower follower) {
        Pose closeHive = CloseHiveToFarHive.ROUTINE.startPose;
        Pose farHiveArrival = CloseHiveToFarHive.END_POSE;
        // Keep the arrival heading on the connector, then let the next route set its heading.
        Pose farHiveDeparture = FarHiveToClose.ROUTINE.startPose.withHeading(farHiveArrival.heading());
        Pose parkStart = ParkLeaveSimple.ROUTINE.startPose;

        return sequential(
                checkHiveAndSignal(follower, "Starting close hive"),
                CloseHiveToGarden.ROUTINE.buildCommand.apply(follower),
                checkHiveAndSignal(follower, "Close hive after garden"),
                CloseHiveToFarHive.ROUTINE.buildCommand.apply(follower),
                checkHiveAndSignal(follower, "Far hive"),
                follow(follower, line(farHiveArrival, farHiveDeparture).constant(farHiveArrival)),
                FarHiveToClose.ROUTINE.buildCommand.apply(follower),
                checkHiveAndSignal(follower, "Final close hive"),
                follow(follower, line(closeHive, parkStart).linear(closeHive, parkStart)),
                follow(follower, ParkLeaveSimple.path1())
        );
    }

    private Command checkHiveAndSignal(Follower follower, String label) {
        return sequential(
                checkHive(follower, label),
                conditional(
                        () -> cellState == HiveCellState.UP,
                        sequential(
                                instant(() -> hiveLight.setPosition(LIGHT_PURPLE)),
                                // Shoot a game piece here when the shooter is wired in.
                                waitMs(SHOT_PAUSE_MS),
                                instant(() -> hiveLight.setPosition(LIGHT_OFF))
                        ),
                        instant(() -> hiveLight.setPosition(
                                cellState == HiveCellState.DOWN ? LIGHT_ORANGE : LIGHT_OFF))
                )
        );
    }

    private Command checkHive(Follower follower, String label) {
        ElapsedTime timer = new ElapsedTime();
        double[] previousFrame = new double[1];

        return Command.build()
                .setStart(() -> {
                    follower.stop();
                    hiveLight.setPosition(LIGHT_OFF);
                    cellState = HiveCellState.UNKNOWN;
                    previousFrame[0] = hiveDetector.latestFrameTimestamp();
                    timer.reset();
                })
                .setExecute(() -> {
                    cellState = hiveDetector.update(telemetry, previousFrame[0]);
                    hiveDetector.addAprilTagTelemetry(telemetry);
                })
                .setDone(() -> cellState != HiveCellState.UNKNOWN
                        || timer.milliseconds() >= HIVE_CHECK_TIMEOUT_MS)
                .setEnd(endCondition -> telemetry.log().add("%s: %s", label, cellState));
    }
}
