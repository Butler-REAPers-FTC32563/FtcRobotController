package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    public static final DcMotorSimple.Direction LEFT_SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;

    private final DcMotorEx motor;
    private final CRServo leftServo;
    private final CRServo rightServo;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "intake_motor");
        leftServo = hardwareMap.get(CRServo.class, "intake_servo_left");
        rightServo = hardwareMap.get(CRServo.class, "intake_servo_right");
        setPower(0.0);
    }

    public void setPower(double power) {
        motor.setPower(power);
        leftServo.setPower(power);
        rightServo.setPower(power);
    }

    public void setServoDirection(DcMotorSimple.Direction leftDirection) {
        leftServo.setDirection(leftDirection);
        rightServo.setDirection(leftDirection.inverted());
    }

    public double leftServoPower() {
        return leftServo.getPower();
    }

    public double rightServoPower() {
        return rightServo.getPower();
    }
}
