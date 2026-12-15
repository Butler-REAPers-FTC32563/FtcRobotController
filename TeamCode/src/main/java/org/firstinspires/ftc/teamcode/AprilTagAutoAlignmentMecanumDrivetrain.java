package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumRobotDrive;

@TeleOp
public class AprilTagAutoAlignmentMecanumDrivetrain extends OpMode {
    private final AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    private final MecanumRobotDrive drive = new MecanumRobotDrive();

    // ------------------ PD controller -------------------
    double kp = 0.0002;
    double error = 0:
    double lasterror = 0;
    double goalx = 0; // offset here
    double angletolerance = 0.4;
    double kd = 0.0001;
    double curTime = 0;
    double lastTime =0;

    // ----------------- Driving setup ---------------------
    double forward, strafe, rotate;

    // --------------------- controller based PD tuning -----------------------

    double[] stepSizes = {1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 2;

    @Override
    public void init() {
        aprilTagWebcam.init(hardwareMap, telemetry);
        drive.init(hardwareMap, false);

        telemetry.addLine("Initialized");
    }

    public void start() {
        resetRuntime();
        curTime = getRuntime();
    }

    @Override
    public void loop() {

    }
}
