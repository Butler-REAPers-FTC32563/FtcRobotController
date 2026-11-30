package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("front_left_motor");
        c.frontRightName.set("front_right_motor");
        c.backLeftName.set("back_left_motor");
        c.backRightName.set("back_right_motor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.473289790115957);
        c.yPodOffset.set(7.894042608306164);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1748974516922429);
                Controller secondaryTranslationalForward = Controller.proportional(0.0646199350543043);
                Controller primaryTranslationalLateral = Controller.proportional(0.20532313573377065);
                Controller secondaryTranslationalLateral = Controller.proportional(0.07586141231839817);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017054011726514204));
                c.brake.set(Controller.proportionalFeedforward(0.014495909967537073));

                c.headingFeedback.set(Controller.proportional(3.845625625078169));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.046772183321548276, 0.004882285467010799));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07168596767138338, 0.06882576390719639));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.54875201106463E-4, 0.0010570228277448769));

                c.maxAccelerationConstraint.set(40.0); // inches/second^2
                c.maxVelocityConstraint.set(30.0); // inches/second
                c.maxAchievableForwardVelocity.set(59.8763404174113);
                c.maxAchievableStrafeVelocity.set(49.364601336591676);
                c.naturalForwardDeceleration.set(38.26463364865823);
                c.naturalStrafeDeceleration.set(50.684949545472534);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}