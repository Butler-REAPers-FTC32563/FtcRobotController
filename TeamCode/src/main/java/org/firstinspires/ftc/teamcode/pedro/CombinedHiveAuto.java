package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Combined Hive Auto", group = "Autonomous")
public class CombinedHiveAuto extends OpMode {
    private enum State {
        CLOSE_HIVE_TO_GARDEN,
        CLOSE_HIVE_TO_FAR_HIVE,
        FAR_HIVE_TO_CLOSE,
        DONE
    }

    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose closeHiveStart = poses.of(58.75, 7.25, 90);
    private final Pose gardenReturn = poses.of(58.75, 7.15, 90);
    private final Pose farHive = poses.of(60.75, 134.75, -90);

    private Follower follower;
    private Path[] gardenPaths;
    private Path[] farHivePaths;
    private Path[] returnPaths;
    private State state;
    private Path[] activePaths;
    private int pathIndex;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(closeHiveStart);
        follower.update();
        gardenPaths = closeHiveToGarden();
        farHivePaths = closeHiveToFarHive();
        returnPaths = farHiveToClose();
    }

    @Override
    public void start() {
        startRoute(State.CLOSE_HIVE_TO_GARDEN, gardenPaths);
    }

    @Override
    public void loop() {
        follower.update();
        if (state != State.DONE && !follower.isBusy()) {
            advancePath();
        }

        telemetry.addData("Route", state);
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    private void startRoute(State nextState, Path[] paths) {
        state = nextState;
        activePaths = paths;
        pathIndex = 0;
        follower.follow(activePaths[pathIndex]);
    }

    private void advancePath() {
        pathIndex++;
        if (pathIndex < activePaths.length) {
            follower.follow(activePaths[pathIndex]);
            return;
        }

        switch (state) {
            case CLOSE_HIVE_TO_GARDEN:
                startRoute(State.CLOSE_HIVE_TO_FAR_HIVE, farHivePaths);
                break;
            case CLOSE_HIVE_TO_FAR_HIVE:
                startRoute(State.FAR_HIVE_TO_CLOSE, returnPaths);
                break;
            case FAR_HIVE_TO_CLOSE:
                state = State.DONE;
                break;
        }
    }

    private Path[] closeHiveToGarden() {
        Pose exit = poses.of(58.75, 10.75, 90);
        Pose garden = poses.of(10.75, 6.75, 180);
        Pose returnControl1 = poses.of(34.75, 67.75, 0);
        Pose returnControl2 = poses.of(25.75, 22.75, 0);

        return new Path[] {
                Paths.line(closeHiveStart, exit).constant(exit),
                Paths.line(exit, garden).constant(garden),
                Paths.curve(garden, returnControl1, returnControl2, gardenReturn).linear(garden, gardenReturn)
        };
    }

    private Path[] closeHiveToFarHive() {
        Pose farApproach = poses.of(28.75, 118.75, 90);
        Pose approachControl = poses.of(0, 28.75, 0);
        Pose hiveControl = poses.of(65.1404, 87.9223, 0);
        Pose exit = poses.of(58.75, 124.75, -90);
        Pose side = poses.of(46.75, 124.75, 90);
        Pose sideEnd = poses.of(46.75, 130.75, 90);
        Pose returnControl1 = poses.of(60.5683, 68.0099, 0);
        Pose returnControl2 = poses.of(64.75, 121.75, 0);

        return new Path[] {
                Paths.curve(gardenReturn, approachControl, farApproach).constant(farApproach),
                Paths.curve(farApproach, hiveControl, farHive).linear(farApproach, farHive),
                Paths.line(farHive, exit).constant(exit),
                Paths.line(exit, side).constant(side),
                Paths.line(side, sideEnd).constant(sideEnd),
                Paths.curve(sideEnd, returnControl1, returnControl2, farHive).linear(sideEnd, farHive)
        };
    }

    private Path[] farHiveToClose() {
        Pose exit = poses.of(58.75, 124.75, -90);
        Pose closeApproach = poses.of(22.75, 46.75, 180);
        Pose approachControl = poses.of(13.75, 118.75, 0);
        Pose side = poses.of(12.75, 46.75, 180);
        Pose returnControl1 = poses.of(55.7465, 50.5173, 0);
        Pose returnControl2 = poses.of(4.75, 19.75, 0);

        return new Path[] {
                Paths.line(farHive, exit).constant(exit),
                Paths.curve(exit, approachControl, closeApproach).linear(exit, closeApproach),
                Paths.line(closeApproach, side).constant(side),
                Paths.curve(side, returnControl1, returnControl2, closeHiveStart).linear(side, closeHiveStart)
        };
    }
}
