package org.firstinspires.ftc.teamcode.pedro;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "FarHiveToClose", group = "Autonomous")
public class FarHiveToClose extends PedroAuto {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(61.75, 134.25, 90);
    private static final Pose path1 = poseFactory.of(58.75, 124.75, -90);
    private static final Pose point2Start = poseFactory.of(58.75, 124.75, -90);
    private static final Pose point2 = poseFactory.of(22.75, 46.75, 180);
    private static final Pose point2Control1 = poseFactory.of(13.75, 118.75, 0);
    private static final Pose point3 = poseFactory.of(12.75, 46.75, 180);
    private static final Pose point4Start = poseFactory.of(12.75, 46.75, 180);
    static final Pose END_POSE = poseFactory.of(58.75, 7.25, 90);
    private static final Pose point4Control1 = poseFactory.of(55.7465, 50.5173, 0);
    private static final Pose point4Control2 = poseFactory.of(4.75, 19.75, 0);

    static final Routine ROUTINE = new Routine("FarHiveToClose", start, FarHiveToClose::autoRoutine);

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

    private static Command autoRoutine(Follower follower) {
        return autoRoutine(follower, start);
    }

    static Command autoRoutine(Follower follower, Pose startPose) {
        return sequential(
                follow(follower, path1(startPose)),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
        );
    }

    public static Path path1() {
        return path1(start);
    }

    private static Path path1(Pose startPose) {
        return Paths.line(startPose, path1).constant(path1);
    }

    public static Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public static Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public static Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, END_POSE)
                .linear(point4Start, END_POSE);
    }
}
