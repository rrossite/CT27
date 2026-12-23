package first.robot.drive;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.Telemetry;

import first.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Publishes plot data under "Tune/Out/" so drive tuning can be judged on the dashboard.
 * This is output only: it never changes how the robot behaves.
 *
 * <p>Plots published:
 * <ul>
 *   <li>Commanded speed, before and after the slew limiter, next to the actual speed</li>
 *   <li>Heading target next to the actual heading</li>
 *   <li>Current limit status</li>
 * </ul>
 *
 * <p>Battery voltage and motor currents are in RobotHealthTelemetry and ModuleTelemetry, which always run.
 *
 * <p>How to use it (only while Robot.TUNING is true):
 * <ul>
 *   <li>Drive code: call recordDriveCommand() and recordHeadingTarget() every loop.</li>
 *   <li>RobotContainer constructor: call startCurrentSignals() once.</li>
 *   <li>Drive code: call recordDriveCommand(), recordRotationCommand() and recordHeadingTarget().</li >
 *   <li>RobotContainer.updateTuning(): call publish() every loop.</li>
 * </ul>
 */
public class TuningTelemetry {

    private final CommandSwerveDrivetrain drivetrain;
    private final DrivetrainCurrentLimits currentLimits;

    // Latest values handed over by the drive code, in the operator-perspective frame
    private double rawSpeedX;
    private double rawSpeedY;
    private double slewedSpeedX;
    private double slewedSpeedY;
    private double headingTargetDegrees;
    private double rawRotationalRate;
    private double slewedRotationalRate;

    public TuningTelemetry(CommandSwerveDrivetrain drivetrain, DrivetrainCurrentLimits currentLimits) {
        this.drivetrain = drivetrain;
        this.currentLimits = currentLimits;
    }

    // =====================================================================
    // VALUES HANDED OVER BY THE DRIVE CODE
    // =====================================================================

    /**
     * Remembers the commanded speeds for the next publish().
     * "Raw" includes the speed scale and slow mode, but not the slew limiter.
     */
    public void recordDriveCommand(double rawX, double rawY, double slewedX, double slewedY) {
        rawSpeedX = rawX;
        rawSpeedY = rawY;
        slewedSpeedX = slewedX;
        slewedSpeedY = slewedY;
    }

    /** Remembers the commanded rotation rates (rad/s). Not called while heading lock is steering. */
    public void recordRotationCommand(double raw, double slewed) {
        rawRotationalRate = raw;
        slewedRotationalRate = slewed;
    }

    /** Remembers the heading target. When not heading-locked, pass the current heading to keep the plot flat. */
    public void recordHeadingTarget(double targetDegrees) {
        headingTargetDegrees = targetDegrees;
    }

    // =====================================================================
    // PUBLISHING
    // =====================================================================

    /**
     * Call every loop while tuning.
     *
     * @param operatorHeading robot heading in the operator-perspective frame (same frame as the target)
     */
    public void publish(Rotation2d operatorHeading) {
        publishCommandedSpeeds();
        publishActualSpeeds(operatorHeading);
        publishHeading(operatorHeading);
        currentLimits.logTelemetry();
    }

    private void publishCommandedSpeeds() {
        Telemetry.log("Tune/Out/Cmd X Raw (mps)", rawSpeedX);
        Telemetry.log("Tune/Out/Cmd Y Raw (mps)", rawSpeedY);
        Telemetry.log("Tune/Out/Cmd X Slewed (mps)", slewedSpeedX);
        Telemetry.log("Tune/Out/Cmd Y Slewed (mps)", slewedSpeedY);
        Telemetry.log("Tune/Out/Cmd Rot Raw (radps)", rawRotationalRate);
        Telemetry.log("Tune/Out/Cmd Rot Slewed (radps)", slewedRotationalRate);
    }

    private void publishActualSpeeds(Rotation2d operatorHeading) {
        // Measured speed is robot-relative; rotate it into the driver's frame to match the commands
        ChassisVelocities actual = drivetrain.getState().Velocity;
        Translation2d driverVelocity = new Translation2d(actual.vx, actual.vy).rotateBy(operatorHeading);

        Telemetry.log("Tune/Out/Actual X (mps)", driverVelocity.getX());
        Telemetry.log("Tune/Out/Actual Y (mps)", driverVelocity.getY());
    }

    private void publishHeading(Rotation2d operatorHeading) {
        Telemetry.log("Tune/Out/Heading Target (deg)", headingTargetDegrees);
        Telemetry.log("Tune/Out/Heading Actual (deg)", operatorHeading.getDegrees());
    }
}
