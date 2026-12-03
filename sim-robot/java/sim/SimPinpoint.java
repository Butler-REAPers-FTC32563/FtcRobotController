package sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Ideal odometry backed by the simulator's chassis pose and velocity. */
final class SimPinpoint extends GoBildaPinpointDriver {
    private final SimWorld world;
    private final SimPhysics physics;
    private double worldX, worldY, headingOffset;
    private double originX, originY;
    private double x, y, heading, vx, vy, turn;
    private double xOffset, yOffset, encoderX, encoderY;
    private double ticksPerInch = 19.89436789 * 25.4;

    SimPinpoint(SimWorld world) {
        super(Fakes.proxy(I2cDeviceSynchSimple.class, "pinpoint i2c", null), true);
        this.world = world;
        physics = world.physics();
        resetPosAndIMU();
    }

    @Override
    public void update() {
        world.hardwareDelay(3);
        synchronized (this) {
            sample();
        }
    }

    private void sample() {
        double cos = Math.cos(headingOffset);
        double sin = Math.sin(headingOffset);
        double dx = physics.x - worldX;
        double dy = physics.y - worldY;
        x = originX + dx * cos - dy * sin;
        y = originY + dx * sin + dy * cos;
        heading = physics.heading() + headingOffset;
        vx = physics.vForward * Math.cos(heading) - physics.vLeft * Math.sin(heading);
        vy = physics.vForward * Math.sin(heading) + physics.vLeft * Math.cos(heading);
        turn = physics.vTurn;
    }

    synchronized void step(double dt) {
        encoderX += (physics.vForward - xOffset * physics.vTurn) * dt * ticksPerInch;
        encoderY += (physics.vLeft + yOffset * physics.vTurn) * dt * ticksPerInch;
    }

    @Override
    public synchronized void setPosition(Pose2D pose) {
        double newX = pose.getX(DistanceUnit.INCH);
        double newY = pose.getY(DistanceUnit.INCH);
        double newHeading = pose.getHeading(AngleUnit.RADIANS);
        if (world.autonomous && (newX != 0 || newY != 0)) {
            // Match upstream's convention of placing the bot at its autonomous starting pose.
            world.onOtosSetPosition(newX, newY, newHeading);
        }
        setFrame(newX, newY, newHeading);
    }

    private void setFrame(double newX, double newY, double newHeading) {
        worldX = physics.x;
        worldY = physics.y;
        originX = newX;
        originY = newY;
        headingOffset = newHeading - physics.heading();
        sample();
    }

    @Override
    public synchronized void resetPosAndIMU() {
        encoderX = 0;
        encoderY = 0;
        setFrame(0, 0, 0);
    }

    @Override
    public void recalibrateIMU() {
        // The ideal heading sensor has no drift.
    }

    @Override
    public synchronized void setOffsets(double x, double y, DistanceUnit unit) {
        xOffset = unit.toInches(x);
        yOffset = unit.toInches(y);
    }

    @Override
    public void setEncoderDirections(EncoderDirection x, EncoderDirection y) {
        // The simulated pods are mounted to match the configured directions.
    }

    @Override
    public synchronized void setEncoderResolution(GoBildaOdometryPods pods) {
        ticksPerInch = (pods == GoBildaOdometryPods.goBILDA_4_BAR_POD ? 19.89436789 : 13.26291192) * 25.4;
    }

    @Override
    public synchronized void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) {
        ticksPerInch = ticksPerUnit * unit.fromInches(1);
    }

    @Override
    public DeviceStatus getDeviceStatus() {
        return DeviceStatus.READY;
    }

    @Override
    public synchronized Pose2D getPosition() {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, heading);
    }

    @Override
    public synchronized double getPosX(DistanceUnit unit) { return unit.fromInches(x); }

    @Override
    public synchronized double getPosY(DistanceUnit unit) { return unit.fromInches(y); }

    @Override
    public synchronized double getHeading(AngleUnit unit) { return unit.fromRadians(heading); }

    @Override
    public synchronized double getHeading(UnnormalizedAngleUnit unit) { return unit.fromRadians(heading); }

    @Override
    public synchronized double getVelX(DistanceUnit unit) { return unit.fromInches(vx); }

    @Override
    public synchronized double getVelY(DistanceUnit unit) { return unit.fromInches(vy); }

    @Override
    public synchronized double getHeadingVelocity(UnnormalizedAngleUnit unit) { return unit.fromRadians(turn); }

    @Override
    public synchronized int getEncoderX() { return (int) Math.round(encoderX); }

    @Override
    public synchronized int getEncoderY() { return (int) Math.round(encoderY); }
}
