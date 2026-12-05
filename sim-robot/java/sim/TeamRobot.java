package sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

/** Desktop hardware for the team's mecanum robot. */
public final class TeamRobot extends SimRobot {
    private static final String INTAKE = "intake_motor";
    private static final String CAMERA_SERVO = "camera_servo";
    private static final String LIGHT = "test_light";

    private SimPinpoint pinpoint;
    private IMU imu;
    private ServoImplEx light;
    private volatile double yawZero;

    public TeamRobot() {
        add(Kind.MOTOR, wheels());
        add(Kind.MOTOR, INTAKE);
        add(Kind.CRSERVO, "intake_servo_left", "intake_servo_right");
        add(Kind.SERVO, CAMERA_SERVO, LIGHT);
        add(Kind.LIMELIGHT, "limeLight");

        // Placeholder chassis and drivetrain dimensions until the actual robot is measured.
        trackIn = 13;
        wheelbaseIn = 11;
        startX = 58.75;
        startY = 9;
        startHeading = Math.PI / 2;
    }

    @Override
    protected void attached() {
        pinpoint = new SimPinpoint(world);
        imu = Fakes.proxy(IMU.class, "imu", (method, args) -> switch (method) {
            case "initialize" -> {
                yawZero = physics.heading();
                yield true;
            }
            case "resetYaw" -> {
                yawZero = physics.heading();
                yield null;
            }
            case "getRobotYawPitchRollAngles" -> new YawPitchRollAngles(
                    AngleUnit.RADIANS, physics.heading() - yawZero, 0, 0, System.nanoTime());
            case "getRobotAngularVelocity" -> new AngularVelocity(
                    AngleUnit.RADIANS, 0, 0, (float) physics.vTurn, System.nanoTime()).toAngleUnit((AngleUnit) args[0]);
            default -> Fakes.NOT_HANDLED;
        });
        ServoControllerEx controller = Fakes.proxy(ServoControllerEx.class, LIGHT, (method, args) -> switch (method) {
            case "setServoPosition" -> {
                servo(LIGHT).device.setPosition((double) args[1]);
                yield null;
            }
            case "getServoPosition" -> servo(LIGHT).device.getPosition();
            default -> Fakes.NOT_HANDLED;
        });
        light = new ServoImplEx(controller, 0, new ServoConfigurationType());
    }

    Object extraDevice(Class<?> type, String name) {
        return switch (name) {
            case "pinpoint" -> type == GoBildaPinpointDriver.class ? pinpoint : null;
            case "imu" -> type == IMU.class ? imu : null;
            case LIGHT -> type == ServoImplEx.class ? light : null;
            default -> null;
        };
    }

    @Override
    public String displayName() {
        return "Team mecanum";
    }

    @Override
    public String modelFile() {
        return "robots/team.json";
    }

    @Override
    public String[] wheels() {
        return new String[]{"front_left_motor", "front_right_motor", "back_left_motor", "back_right_motor"};
    }

    @Override
    public int mount(String name) {
        return name.equals("back_right_motor") ? -1 : 1;
    }

    @Override
    public List<double[]> outline() {
        return List.of(new double[]{0, 0, 3, 7, 8, 3});
    }

    @Override
    public void step(double dt) {
        pinpoint.step(dt);
        SimMotor intake = motor(INTAKE);
        intake.mechanismRpm = approach(intake.mechanismRpm,
                freeRpm(INTAKE) * intake.mechanismPower() * physics.voltScale(), 0.1, dt);
    }

    @Override
    protected void reset() {
        pinpoint.resetPosAndIMU();
    }

    @Override
    public double[] cameraPose() {
        double[] point = physics.toField(4, 0);
        double tilt = (servo(CAMERA_SERVO).physical - 0.5) * Math.PI / 2;
        return new double[]{point[0], point[1], 7, physics.heading(), tilt};
    }
}
