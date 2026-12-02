package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Full Auto", group = "Autonomous")
public class FullAuto extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Close hive to garden and back
    private final Pose start = poseFactory.of(58.75, 7.25, 90);
    private final Pose gardenPoint1 = poseFactory.of(58.75, 10.75, 90);
    private final Pose gardenPoint2 = poseFactory.of(10.75, 6.75, 180);
    private final Pose gardenEnd = poseFactory.of(58.75, 7.15, 90);
    private final Pose gardenControl1 = poseFactory.of(34.75, 67.75, 0);
    private final Pose gardenControl2 = poseFactory.of(25.75, 22.75, 0);

    // Close hive to far hive
    private final Pose farPoint1 = poseFactory.of(28.75, 118.75, 90);
    private final Pose farControl1 = poseFactory.of(0, 28.75, 0);
    private final Pose farPoint2 = poseFactory.of(60.75, 134.75, -90);
    private final Pose farControl2 = poseFactory.of(65.1404, 87.9223, 0);
    private final Pose farPoint3 = poseFactory.of(58.75, 124.75, -90);
    private final Pose farPoint4 = poseFactory.of(46.75, 124.75, 90);
    private final Pose farPoint5 = poseFactory.of(46.75, 130.75, 90);
    private final Pose farControl6a = poseFactory.of(60.5683, 68.0099, 0);
    private final Pose farControl6b = poseFactory.of(64.75, 121.75, 0);

    // Far hive to close hive
    private final Pose closePoint2 = poseFactory.of(22.75, 46.75, 180);
    private final Pose closeControl2 = poseFactory.of(13.75, 118.75, 0);
    private final Pose closePoint3 = poseFactory.of(12.75, 46.75, 180);
    private final Pose closeEnd = poseFactory.of(58.75, 7.25, 90);
    private final Pose closeControl4a = poseFactory.of(55.7465, 50.5173, 0);
    private final Pose closeControl4b = poseFactory.of(4.75, 19.75, 0);

    public Command autoRoutine() {
        return sequential(
                // Close hive to garden
                follow(follower, gardenPath1()),
                follow(follower, gardenPath2()),
                follow(follower, gardenPath3()),

                // Close hive to far hive
                follow(follower, farPath1()),
                follow(follower, farPath2()),
                follow(follower, farPath3()),
                follow(follower, farPath4()),
                follow(follower, farPath5()),
                follow(follower, farPath6()),

                // Far hive to close hive
                follow(follower, closePath1()),
                follow(follower, closePath2()),
                follow(follower, closePath3()),
                follow(follower, closePath4())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path gardenPath1() {
        return Paths.line(start, gardenPoint1)
                .constant(gardenPoint1);
    }

    public Path gardenPath2() {
        return Paths.line(gardenPoint1, gardenPoint2)
                .constant(gardenPoint2);
    }

    public Path gardenPath3() {
        return Paths.curve(
                gardenPoint2,
                gardenControl1,
                gardenControl2,
                gardenEnd
        ).linear(gardenPoint2, gardenEnd);
    }

    public Path farPath1() {
        return Paths.curve(gardenEnd, farControl1, farPoint1)
                .constant(farPoint1);
    }

    public Path farPath2() {
        return Paths.curve(farPoint1, farControl2, farPoint2)
                .linear(farPoint1, farPoint2);
    }

    public Path farPath3() {
        return Paths.line(farPoint2, farPoint3)
                .constant(farPoint3);
    }

    public Path farPath4() {
        return Paths.line(farPoint3, farPoint4)
                .constant(farPoint4);
    }

    public Path farPath5() {
        return Paths.line(farPoint4, farPoint5)
                .constant(farPoint5);
    }

    public Path farPath6() {
        return Paths.curve(
                farPoint5,
                farControl6a,
                farControl6b,
                farPoint2
        ).linear(farPoint5, farPoint2);
    }

    public Path closePath1() {
        return Paths.line(farPoint2, farPoint3)
                .constant(farPoint3);
    }

    public Path closePath2() {
        return Paths.curve(farPoint3, closeControl2, closePoint2)
                .linear(farPoint3, closePoint2);
    }

    public Path closePath3() {
        return Paths.line(closePoint2, closePoint3)
                .constant(closePoint3);
    }

    public Path closePath4() {
        return Paths.curve(
                closePoint3,
                closeControl4a,
                closeControl4b,
                closeEnd
        ).linear(closePoint3, closeEnd);
    }
}