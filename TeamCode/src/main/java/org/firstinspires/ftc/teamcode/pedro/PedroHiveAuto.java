package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector.HiveCellState;

@Autonomous(name = "Pedro Hive Auto", group = "Autonomous")
public class PedroHiveAuto extends LinearOpMode {
    private static final double HIVE_CHECK_TIMEOUT_MS = 750;

    private HiveDetector hiveDetector;
    private HiveCellState cellState = HiveCellState.UNKNOWN;

    @Override
    public void runOpMode() {
        hiveDetector = new HiveDetector(hardwareMap, telemetry);
        hardwareMap.get(Servo.class, "camera_servo").setPosition(0.5);

        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(PedroCodeFull.ROUTINE.startPose);
        follower.update();

        telemetry.addLine("Ready. Start at the PedroCode starting pose, facing the hive.");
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
                telemetry.update();
            }
        } finally {
            follower.stop();
            hiveDetector.stop();
        }
    }

    private Command buildAuto(Follower follower) {
        // PedroCodeFull returns to its starting pose before the second hive check.
        Pose hivePose = PedroCodeFull.ROUTINE.startPose;
        Pose parkStart = ParkLeaveSimple.ROUTINE.startPose;

        return sequential(
                checkHive(follower, "First hive check"),
                conditional(
                        () -> cellState == HiveCellState.UP,
                        sequential(
                                // Shoot the first game piece here.
                                PedroCodeFull.ROUTINE.buildCommand.apply(follower),
                                checkHive(follower, "Second hive check")
                                // If the cell is UP, shoot the second game piece here.
                        ),
                        Command.NOOP
                ),
                follow(follower, line(hivePose, parkStart).linear(hivePose, parkStart)),
                follow(follower, ParkLeaveSimple.path1())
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
