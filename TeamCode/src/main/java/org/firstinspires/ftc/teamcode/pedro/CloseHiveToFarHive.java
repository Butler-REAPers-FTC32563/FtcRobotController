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
    private static final Pose point2 = poseFactory.of(61.75, 118.75, -90);
    private static final Pose point3 = poseFactory.of(61.75, 134.75, -90);
    private static final Pose point4 = poseFactory.of(58.75, 124.75, -90);
    private static final Pose point5 = poseFactory.of(46.75, 124.75, 90);
    private static final Pose point6 = poseFactory.of(46.75, 130.75, 90);
    private static final Pose point7 = poseFactory.of(61.75, 118.75, -90);
    static final Pose END_POSE = poseFactory.of(61.75, 134.75, -90);

    static final Routine ROUTINE = new Routine("CloseHiveToFarHive", start, CloseHiveToFarHive::autoRoutine);

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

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

    public static Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }

    public static Path path2() {
        return Paths.line(path1, point2).constant(point2);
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
        return Paths.line(point5, point6).constant(point6);
    }

    public static Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public static Path path8() {
        return Paths.line(point7, END_POSE).constant(END_POSE);
    }
}
