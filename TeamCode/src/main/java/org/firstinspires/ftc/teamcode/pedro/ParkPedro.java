package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class ParkPedro extends PedroAuto {

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose start = poseFactory.of(56, 8, 90);
    private static final Pose park = poseFactory.of(10.75, 94.75, 90);
    private static final Pose control = poseFactory.of(19.75, 34.75, 0);

    private static final Routine ROUTINE = new Routine("ParkPedro", start,
            follower -> follow(follower, path1()));

    @Override
    protected Routine selectRoutine() {
        return ROUTINE;
    }

    public static Path path1() {
        return path1(start);
    }

    static Path path1(Pose startPose) {
        return Paths.curve(startPose, control, park).constant(park);
    }
}
