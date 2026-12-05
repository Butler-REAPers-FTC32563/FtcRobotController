package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous
final class ParkLeaveSimple extends PedroAuto {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(132, 70, 90);
    private static final Pose path1 = poseFactory.of(132, 48, 90);

    static final Routine ROUTINE = new Routine("AutoPath", start, ParkLeaveSimple::autoRoutine);

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

    private static Command autoRoutine(Follower follower) {
        return sequential(
                follow(follower, path1())
        );
    }

    public static Path path1() {
        return line(start, path1).linear(start, path1);
    }


}
