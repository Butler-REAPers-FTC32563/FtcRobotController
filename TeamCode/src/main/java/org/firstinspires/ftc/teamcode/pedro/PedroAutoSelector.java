package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Pedro Auto Selector", group = "Autonomous")
public class PedroAutoSelector extends PedroAuto {
    private static final Routine[] ROUTINES = {
            CloseHiveToGarden.ROUTINE,
            CloseHiveToFarHive.ROUTINE,
            FarHiveToClose.ROUTINE
    };

    @Override
    protected Routine selectRoutine() {
        int selection = 0;
        boolean wasUp = gamepad1.dpad_up;
        boolean wasDown = gamepad1.dpad_down;
        boolean wasA = gamepad1.a;

        while (opModeInInit()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean a = gamepad1.a;

            if (up && !wasUp) {
                selection = (selection + ROUTINES.length - 1) % ROUTINES.length;
            } else if (down && !wasDown) {
                selection = (selection + 1) % ROUTINES.length;
            }

            if (a && !wasA) {
                return ROUTINES[selection];
            }

            wasUp = up;
            wasDown = down;
            wasA = a;

            telemetry.addData("Routine", "%s (%d/%d)",
                    ROUTINES[selection].name, selection + 1, ROUTINES.length);
            telemetry.addLine("D-pad up/down to browse. Press A to confirm, then press START.");
            telemetry.update();
            idle();
        }

        if (!isStopRequested()) {
            telemetry.addLine("No routine confirmed. Tap INIT again and press A before START.");
            telemetry.update();
        }
        return null;
    }
}
