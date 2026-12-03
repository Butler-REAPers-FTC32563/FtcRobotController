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


    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(58.75, 7.25, 90);
    private static final Pose path1 = poseFactory.of(28.75, 118.75, 90);
    private static final Pose path1Control1 = poseFactory.of(0, 28.75, 0);
    private static final Pose point2Start = poseFactory.of(28.75, 118.75, 90);
    private static final Pose point2 = poseFactory.of(60.75, 134.75, -90);
    private static final Pose point2Control1 = poseFactory.of(65.1404, 87.9223, 0);
    private static final Pose point3 = poseFactory.of(58.75, 124.75, -90);
    private static final Pose point4 = poseFactory.of(46.75, 124.75, 90);
    private static final Pose point5 = poseFactory.of(46.75, 130.75, 90);
    private static final Pose point6Start = poseFactory.of(46.75, 130.75, 90);
    static final Pose END_POSE = poseFactory.of(60.75, 134.75, -90);
    private static final Pose point6Control1 = poseFactory.of(60.5683, 68.0099, 0);
    private static final Pose point6Control2 = poseFactory.of(64.75, 121.75, 0);

    static final Routine ROUTINE = new Routine("CloseHiveToFarHive", start, CloseHiveToFarHive::autoRoutine);

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

    private static Command autoRoutine(Follower follower) {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }

    public static Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public static Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public static Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public static Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public static Path path6() {
        return Paths.curve(point6Start, point6Control1, point6Control2, END_POSE)
                .linear(point6Start, END_POSE);
    }
}
