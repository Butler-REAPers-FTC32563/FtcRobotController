package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;


import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "CloseHiveToGarden", group = "Autonomous")
public class CloseHiveToGarden extends PedroAuto {


    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(58.75, 7.25, 90);
    private static final Pose point1 = poseFactory.of(58.75, 10.75, 90);
    private static final Pose point2 = poseFactory.of(10.75, 6.75, 180);
    private static final Pose point3Start = poseFactory.of(10.75, 6.75, 180);
    private static final Pose point3 = CloseHiveToFarHive.ROUTINE.startPose;
    private static final Pose point3Control1 = poseFactory.of(34.75, 67.75, 0);
    private static final Pose point3Control2 = poseFactory.of(25.75, 22.75, 0);

    static final Routine ROUTINE = new Routine("CloseHiveToGarden", start, CloseHiveToGarden::autoRoutine);

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

    private static Command autoRoutine(Follower follower) {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3())
        );
    }

    public static Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public static Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public static Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }
}
