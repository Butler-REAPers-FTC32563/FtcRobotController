package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.Function;

abstract class PedroAuto extends LinearOpMode {
    static final class Routine {
        final String name;
        final Pose startPose;
        final Function<Follower, Command> buildCommand;

        Routine(String name, Pose startPose, Function<Follower, Command> buildCommand) {
            this.name = name;
            this.startPose = startPose;
            this.buildCommand = buildCommand;
        }
    }

    protected abstract Routine selectRoutine();

    @Override
    public final void runOpMode() {
        Routine routine = selectRoutine();
        if (routine == null || isStopRequested()) {
            return;
        }

        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(routine.startPose);
        follower.update();

        telemetry.addData("Ready", routine.name);
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        schedule(routine.buildCommand.apply(follower));
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("Routine", routine.name);
            addPathTelemetry(telemetry, follower);
            telemetry.update();
        }
    }

    static void addPathTelemetry(Telemetry telemetry, Follower follower) {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", pose.heading());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
    }
}
