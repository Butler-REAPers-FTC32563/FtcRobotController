package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

final class PedroCodeFull extends PedroAuto {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(58.75, 4.75, 90);
    private static final Pose path1 = poseFactory.of(58.8, 16, 90);
    private static final Pose point2 = poseFactory.of(34.75, 16.75, 180);
    private static final Pose point3 = poseFactory.of(34.75, 7.75, 180);
    private static final Pose point4 = poseFactory.of(16.75, 7.75, 180);
    private static final Pose point5 = poseFactory.of(16.75, 16.75, 90);
    private static final Pose point6 = poseFactory.of(58.75, 4.75, 90);

    static final Routine ROUTINE = new Routine("PedroCode", start, PedroCodeFull::autoRoutine);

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
        return Paths.line(start, path1).constant(path1);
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
}
