package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * Autonomous OpMode that reads the GoBilda Pinpoint odometry and prints
 * its values to telemetry. Useful for verifying the odometry tracks.
 */
@Autonomous(name = "Pinpoint Odometry", group = "Autonomous")
public class PinpointOdometryAuto extends LinearOpMode {

    private GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Configure to match the tuned robot setup (see Constants.localizerConfig)
        pinpoint.setOffsets(-0.737, 4.339, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                     GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // Recalibrate IMU and zero the position before the run
        pinpoint.resetPosAndIMU();
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));

        telemetry.addLine("Pinpoint ready. Waiting for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            telemetry.addLine("Pinpoint Odometry");
            telemetry.addData("X (in)", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Vel X (in/s)", pinpoint.getVelX(DistanceUnit.INCH));
            telemetry.addData("Vel Y (in/s)", pinpoint.getVelY(DistanceUnit.INCH));
            telemetry.addData("Heading Vel (deg/s)", pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.update();
        }
    }
}
