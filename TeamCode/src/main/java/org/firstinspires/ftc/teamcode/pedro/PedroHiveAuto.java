package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector.HiveCellState;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;

@Autonomous(name = "Pedro Hive Auto", group = "Autonomous")
public class PedroHiveAuto extends LinearOpMode {
    private static final double HIVE_CHECK_TIMEOUT_MS = 750;
    private static final double SHOT_PAUSE_MS = 2000;

    private HiveDetector hiveDetector;
    private HiveCellState cellState = HiveCellState.UNKNOWN;

    @Override
    public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        hiveDetector = new HiveDetector(hardwareMap, telemetry);

        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(CloseHiveToGarden.ROUTINE.startPose);
        follower.update();

        telemetry.addLine("CloseHiveToGarden starting");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        try {
            intake.setPower(1.0);
            hiveDetector.start();
            Scheduler.schedule(buildAuto(follower));
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                PedroAuto.addPathTelemetry(telemetry, follower);
                telemetry.update();
            }
        } finally {
            intake.setPower(0.0);
            follower.stop();
            hiveDetector.stop();
        }
    }

    private Command buildAuto(Follower follower) {
        return sequential(
                checkHiveAndPauseForShot(follower, "Starting close hive"),
                CloseHiveToGarden.ROUTINE.buildCommand.apply(follower),
                checkHiveAndPauseForShot(follower, "Close hive after garden"),
                CloseHiveToFarHive.autoRoutine(follower, checkHiveAndPauseForShot(follower, "Far hive")),
                FarHiveToClose.autoRoutine(follower, CloseHiveToFarHive.END_POSE),
                checkHiveAndPauseForShot(follower, "Final close hive"),
                follow(follower, ParkPedro.path1(FarHiveToClose.END_POSE))
        );
    }

    private Command checkHiveAndPauseForShot(Follower follower, String label) {
        return sequential(
                checkHive(follower, label),
                conditional(
                        () -> cellState == HiveCellState.UP,
                        // Shoot a game piece here when the shooter is wired in.
                        waitMs(SHOT_PAUSE_MS),
                        Command.NOOP
                )
        );
    }

    private Command checkHive(Follower follower, String label) {
        ElapsedTime timer = new ElapsedTime();
        double[] previousFrame = new double[1];

        return Command.build()
                .setStart(() -> {
                    follower.stop();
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
