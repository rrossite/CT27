package first.robot.drive;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import first.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Publishes gyro readings next to the same values worked out from the wheels, under "Swerve/Gyro".
 * A large difference between the two usually means wheel slip or a collision.
 */
public class GyroTelemetry {
    private static final double SIGNAL_HZ = 50.0;
    private static final double METERS_PER_SECOND_SQUARED_PER_G = 9.81;

    private final CommandSwerveDrivetrain drivetrain;
    private final TelemetryTable table = Telemetry.getTable("Swerve/Gyro");

    private final StatusSignal<?> accelerationX;
    private final StatusSignal<?> accelerationY;
    private final StatusSignal<?> yawRate;

    private Translation2d previousWheelVelocity = new Translation2d();
    private double previousTimestamp = 0.0;

    public GyroTelemetry(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;

        Pigeon2 pigeon = drivetrain.getPigeon2();
        accelerationX = pigeon.getAccelerationX();
        accelerationY = pigeon.getAccelerationY();
        yawRate = pigeon.getAngularVelocityZWorld();

        BaseStatusSignal.setUpdateFrequencyForAll(SIGNAL_HZ, accelerationX, accelerationY, yawRate);
    }

    /** Call every loop. */
    public void publish() {
        BaseStatusSignal.refreshAll(accelerationX, accelerationY, yawRate);
        SwerveDriveState state = drivetrain.getState();

        publishGyro();
        publishWheelYawRate(state);
        publishWheelAcceleration(state);
    }

    private void publishGyro() {
        double x = accelerationX.getValueAsDouble();
        double y = accelerationY.getValueAsDouble();

        // These include gravity, so a tilted robot reads above zero even when standing still
        table.log("AccelerationX (g)", x);
        table.log("AccelerationY (g)", y);
        // The size of the push is the same whichever way the robot or the gyro is facing
        table.log("AccelerationMagnitude (g)", Math.hypot(x, y));
        table.log("YawRate (degps)", yawRate.getValueAsDouble());
    }

    private void publishWheelYawRate(SwerveDriveState state) {
        // Same units as the gyro so the two lines can be compared directly
        table.log("WheelYawRate (degps)", Math.toDegrees(state.Velocity.omega));
    }

    private void publishWheelAcceleration(SwerveDriveState state) {
        double elapsedSeconds = state.Timestamp - previousTimestamp;
        if (elapsedSeconds <= 0) {
            return;
        }

        // Compare in field directions, otherwise spinning alone would look like acceleration
        ChassisVelocities velocity = state.Velocity;
        Translation2d wheelVelocity =
            new Translation2d(velocity.vx, velocity.vy).rotateBy(state.Pose.getRotation());

        double speedChange = wheelVelocity.minus(previousWheelVelocity).getNorm();
        double accelerationG = speedChange / elapsedSeconds / METERS_PER_SECOND_SQUARED_PER_G;
        table.log("WheelAccelerationMagnitude (g)", accelerationG);

        previousWheelVelocity = wheelVelocity;
        previousTimestamp = state.Timestamp;
    }
}
