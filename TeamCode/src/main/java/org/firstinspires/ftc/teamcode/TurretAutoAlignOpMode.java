package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.HiveDetector;
import org.firstinspires.ftc.teamcode.mechanisms.TurretMechanism;

@TeleOp
public class TurretAutoAlignOpMode extends OpMode {
    private HiveDetector hiveDetector;
    private final TurretMechanism turret = new TurretMechanism();

    private final double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001};
    private int stepIndex = 2;

    @Override
    public void init() {
        turret.init(hardwareMap);
        hiveDetector = new HiveDetector(hardwareMap, telemetry);

        telemetry.addLine("Initialized all mechanisms");
    }

    @Override
    public void start() {
        hiveDetector.start();
        turret.resetTimer();
    }

    @Override
    public void loop() {
        // vision logic
        double bearing = hiveDetector.updateBearingDegrees(telemetry, true);
        turret.update(bearing);

        if (gamepad1.backWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // D-pad left/right adjusts the P gain.
        if (gamepad1.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }

        // D-pad up/down adjusts the D gain.
        if (gamepad1.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }
        if (gamepad1.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }

        if (!Double.isFinite(bearing)) {
            telemetry.addLine("No hive in view. Turret stopped.");
        }
        telemetry.addLine("-------------------------------");
        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (Back Button)", stepSizes[stepIndex]);
    }

    @Override
    public void stop() {
        turret.stop();
        if (hiveDetector != null) {
            hiveDetector.stop();
        }
    }
}
