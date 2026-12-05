package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// mecanum drive + intake + shooter + camera servo
public class MecanumRobotDrive {

    private DcMotorEx frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private Intake intake;
    private DcMotorEx shooterMotor;
    private Servo cameraServo;
    private ServoImplEx testLight; // hive status light
    private IMU imu;
    private double ticksPerRevFL;
    private double ticksPerRevFR;
    private double ticksPerRevBL;
    private double ticksPerRevBR;

    // Most opmodes should not have to remember to set this. 312 is the free
    // speed of the drive motors; an opmode can still override it.
    private static final double DEFAULT_MAX_RPM = 312;
    private double maxRPM = DEFAULT_MAX_RPM;

    // grab all the hardware
    public void init(HardwareMap hwMap) {
     frontLeftMotor = hwMap.get(DcMotorEx.class, "front_left_motor");
     backLeftMotor = hwMap.get(DcMotorEx.class, "back_left_motor");
     frontRightMotor = hwMap.get(DcMotorEx.class, "front_right_motor");
     backRightMotor = hwMap.get(DcMotorEx.class, "back_right_motor");
     intake = new Intake(hwMap);
     shooterMotor = hwMap.tryGet(DcMotorEx.class, "shooter_motor");
     if (shooterMotor != null) {
         shooterMotor.setPower(0);
         shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
     }
     cameraServo = hwMap.get(Servo.class, "camera_servo");
     testLight = hwMap.get(ServoImplEx.class, "test_light");
     testLight.setPwmRange(new PwmControl.PwmRange(500, 2500));

     // light starts off
     testLight.setPosition(0.0);

     backRightMotor.setDirection(DcMotor.Direction.REVERSE);

     frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
     backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
     frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
     backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

     imu = hwMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
        RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
        RevHubOrientationOnRobot.UsbFacingDirection.UP);

        imu.initialize(new IMU.Parameters(RevOrientation));

        // ticks per rev for each wheel
        ticksPerRevFL = frontLeftMotor.getMotorType().getTicksPerRev();
        ticksPerRevFR = frontRightMotor.getMotorType().getTicksPerRev();
        ticksPerRevBL = backLeftMotor.getMotorType().getTicksPerRev();
        ticksPerRevBR = backRightMotor.getMotorType().getTicksPerRev();
    }
    // -1 to 1 for forward/strafe/rotate
    public void drive(double forward, double strafe, double rotate) {
        // combine the inputs for each wheel
        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // Double the divisor to halve all normalized wheel speeds.
        maxPower *= 2.0;

        frontLeftPower = frontLeftPower / maxPower;
        backLeftPower = backLeftPower / maxPower;
        frontRightPower = frontRightPower / maxPower;
        backRightPower = backRightPower / maxPower;

        // power to rpm
        double frontLeftTargetRPM = frontLeftPower * maxRPM;
        double backLeftTargetRPM = backLeftPower * maxRPM;
        double frontRightTargetRPM = frontRightPower * maxRPM;
        double backRightTargetRPM = backRightPower * maxRPM;

        // rpm to ticks per sec
        double frontLeftVelocity = (frontLeftTargetRPM * ticksPerRevFL) / 60.0;
        double backLeftVelocity = (backLeftTargetRPM * ticksPerRevBL) / 60.0;
        double frontRightVelocity = (frontRightTargetRPM * ticksPerRevFR) / 60.0;
        double backRightVelocity = (backRightTargetRPM * ticksPerRevBR) / 60.0;

        // drive motors
        frontLeftMotor.setVelocity(frontLeftVelocity);
        backLeftMotor.setVelocity(backLeftVelocity);
        frontRightMotor.setVelocity(frontRightVelocity);
        backRightMotor.setVelocity(backRightVelocity);
    }

    // intake is its own mechanism now, so it can run without driving
    public void setIntake(double power) {
        intake.setPower(power);
    }

    public void setShooterPower(double power) {
        if (shooterMotor == null) {
            throw new IllegalStateException("Configure a motor named shooter_motor before setting shooter power");
        }
        shooterMotor.setPower(power);
    }

    public boolean hasShooter() {
        return shooterMotor != null;
    }

    public int shooterPositionTicks() {
        return shooterMotor.getCurrentPosition();
    }

    // max motor speed
    public void setMaxRPM(double rpm) {
        maxRPM = rpm;
    }

    // right servo goes opposite left
    public void setIntakeServoDirection(DcMotorSimple.Direction direction) {
        intake.setServoDirection(direction);
    }

    // keep in 0-1 or the sdk throws
    public void setCameraServoPos(double pos) {
        cameraServo.setPosition(Math.max(0.0, Math.min(1.0, pos)));
    }

    // camera servo position
    public double cameraServoPos() {
        return cameraServo.getPosition();
    }

    // status light position 0 to 1, 0 = off
    public void setTestLightPos(double pos) {
        testLight.setPosition(Math.max(0.0, Math.min(1.0, pos)));
    }

    // left servo power
    public double intakeServoLeftPower() {
        return intake.leftServoPower();
    }

    // right servo power
    public double intakeServoRightPower() {
        return intake.rightServoPower();
    }

    // field relative drive; intake is controlled separately
    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        this.drive(newForward, newStrafe, rotate);

    }
    // wheel rpm
    public double frontLeftRPM() {
        return (frontLeftMotor.getVelocity() / ticksPerRevFL) * 60;
    }

    public double frontRightRPM() {
        return (frontRightMotor.getVelocity() / ticksPerRevFR) * 60;
    }

    public double backLeftRPM() {
        return (backLeftMotor.getVelocity() / ticksPerRevBL) * 60;
    }

    public double backRightRPM() {
        return (backRightMotor.getVelocity() / ticksPerRevBR) * 60;
    }

    // Stop everything this wrapper owns. The SDK already powers motors down on a
    // Driver Station STOP, but this leaves a clean state for the next init() of
    // these same hardware objects (the light and intake stay where we set them).
    public void stopAll() {
        if (frontLeftMotor != null) frontLeftMotor.setVelocity(0);
        if (backLeftMotor != null) backLeftMotor.setVelocity(0);
        if (frontRightMotor != null) frontRightMotor.setVelocity(0);
        if (backRightMotor != null) backRightMotor.setVelocity(0);
        if (intake != null) intake.setPower(0.0);
        if (shooterMotor != null) shooterMotor.setPower(0);
        if (testLight != null) testLight.setPosition(0.0);
    }
}
