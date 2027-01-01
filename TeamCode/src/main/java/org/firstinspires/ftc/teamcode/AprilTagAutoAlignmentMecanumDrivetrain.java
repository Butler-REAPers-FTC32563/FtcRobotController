package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;

@TeleOp
public class AprilTagAutoAlignmentMecanumDrivetrain extends OpMode {
    private HiveDetector hiveDetector;
    private final MecanumRobotDrive drive = new MecanumRobotDrive();

    // ------------------ PD controller -------------------
    double kP = 0.01; // 10 degrees of error commands 0.10 turn before drive scaling.
    double error = 0;
    double lasterror = Double.NaN;
    double goalx = 0; // offset here
    double angletolerance = 0.4;
    double kD = 0.0001;
    double curTime = 0;
    double lastTime =0;

    // ----------------- Driving setup ---------------------
    double forward, strafe, rotate;

    // --------------------- controller based PD tuning -----------------------

    double[] stepSizes = {1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 2;

    @Override
    public void init() {
        drive.init(hardwareMap);
        hiveDetector = new HiveDetector(hardwareMap, telemetry);

        telemetry.addLine("Initialized");
    }

    @Override
    public void start() {
        hiveDetector.start();
        resetRuntime();
        curTime = getRuntime();
    }

    @Override
    public void loop() {
        curTime = getRuntime();
        // -------------- get mecanum drive inputs -------------
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // --------------- get april tag info -----------------
        boolean requested = gamepad1.left_trigger > 0.3;
        double bearing = hiveDetector.updateBearingDegrees(telemetry, requested);
        boolean autoAlign = requested && Double.isFinite(bearing);

        // ----------------- auto align rotation logic -----------------

        if (autoAlign) {
            error = goalx - bearing;
            if (Math.abs(error) < angletolerance) {
                rotate = 0;
            } else {
                double pTerm = error * kP;
                double dT = curTime - lastTime;
                double dTerm = dT > 0 && Double.isFinite(lasterror)
                        ? ((error - lasterror) / dT) * kD : 0;

                rotate = Range.clip(pTerm + dTerm, -0.4, 0.4);
            }
            lasterror = error;
            lastTime = curTime;
        } else {
            lasterror = Double.NaN;
        }

        // drive our Motors!
        drive.drive(forward, strafe, rotate);

        // update P and D on the fly
        // 'B' button cycles through the different step sizes for tuning precision.
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length; // Modulo wraps the index back to 0.
        }

        // D-pad left/right adjusts the P Grain
        if (gamepad1.dpadLeftWasPressed()) {
            kP -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            kP += stepSizes[stepIndex];
        }


        // D-pad ip/down adjusts the D gain.
        if (gamepad1.dpadUpWasPressed()) {
            kD += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            kD -= stepSizes[stepIndex];
        }

        // -------------- telemetry --------------
        if (autoAlign) {
            telemetry.addLine("AUTO ALIGN");
            telemetry.addData("Error", error);
        } else {
            telemetry.addLine(requested ? "No hive in view. Manual rotation."
                    : "Manual rotation. Hold left trigger to track the hive.");
        }
        telemetry.addLine("______________________________");
        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", kP);
        telemetry.addData("Tuning D", "%.4f (D-Pad U/D)", kD);
        telemetry.addData("Step Size","%.4f (B Button)", stepSizes[stepIndex]);
    }
    @Override
    public void stop() {
        drive.stopAll();
        if (hiveDetector != null) {
            hiveDetector.stop();
        }
    }
}
