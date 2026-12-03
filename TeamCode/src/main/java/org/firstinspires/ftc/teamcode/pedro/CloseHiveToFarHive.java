package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "CloseHiveToFarHive", group = "Autonomous")
public class CloseHiveToFarHive extends PedroAuto {


    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.75, 7.25, 90);
    private final Pose path1 = poseFactory.of(28.75, 118.75, 90);
    private final Pose path1Control1 = poseFactory.of(0, 28.75, 0);
    private final Pose point2 = poseFactory.of(61.75, 118.75, -90);
    private final Pose point3 = poseFactory.of(61.75, 134.75, -90);
    private final Pose point4 = poseFactory.of(58.75, 124.75, -90);
    private final Pose point5 = poseFactory.of(46.75, 124.75, 90);
    private final Pose point6 = poseFactory.of(46.75, 130.75, 90);
    private final Pose point7 = poseFactory.of(61.75, 118.75, -90);
    private final Pose point8 = poseFactory.of(61.75, 134.75, -90);

    // Autonomous routine
    private static Command autoRoutine(Follower follower) {
        return autoRoutine(follower, Command.NOOP);
    }

    static Command autoRoutine(Follower follower, Command afterPath3) {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                afterPath3,
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }
}
