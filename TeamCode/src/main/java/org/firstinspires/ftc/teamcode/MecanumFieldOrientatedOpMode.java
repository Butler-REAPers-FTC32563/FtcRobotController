package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class MecanumFieldOrientatedOpMode extends MecanumRobotOrientedOpMode {
    @Override
    protected void applyDrive() {
        drive.driveFieldRelative(forward, strafe, rotate);
    }
}
