package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Autonomous OpMode that reads the GoBilda Pinpoint odometry and prints
 * its values to telemetry. Useful for verifying the odometry tracks.
 */
@Autonomous(name = "Pinpoint Odometry", group = "Autonomous")
public class PinpointOdometryAuto extends LinearOpMode {

    private GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        // Configure to match the tuned robot setup (see Constants.localizerConfig)
        pinpoint.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),
                Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get());
        if (Constants.localizerConfig.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(
                    Constants.localizerConfig.ticksPerUnit.get().getAsDouble(),
                    Constants.localizerConfig.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        }
        pinpoint.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get());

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
