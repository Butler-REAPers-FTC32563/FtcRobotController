package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.mechanisms.;
import org.firstinspires.ftc.teamcode.mechanisms.TurretMechanism;

public class TurretAutoAlignOpMode extends OpMode {
    private HiveDetector hiveDetector = new HiveDetector();
    private TurretMechanism turret = new TurretMechanism();

    @Override
    public void init()  {
        hiveDetector.init(hardwareMap, telemetry);
    }
    public void start() {

    }

    @Override
    public void loop() {

    }

}

