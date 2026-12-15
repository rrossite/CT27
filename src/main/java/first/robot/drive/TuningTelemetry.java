package first.robot.drive;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Current;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;

import first.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Publishes plot data under "Tune/Out/" so drive tuning can be judged on the dashboard.
 * This is output only: it never changes how the robot behaves.
 *
 * <p>Plots published:
 * <ul>
 *   <li>Commanded speed, before and after the slew limiter, next to the actual speed</li>
 *   <li>Heading target next to the actual heading</li>
 *   <li>Drive motor stator and supply currents, plus the total supply current</li>
 *   <li>Battery voltage, and the current limit status</li>
 * </ul>
 *
 * <p>How to use it (only while Robot.TUNING is true):
 * <ul>
 *   <li>RobotContainer constructor: call startCurrentSignals() once.</li>
 *   <li>Drive code: call recordDriveCommand(), recordRotationCommand() and recordHeadingTarget().</li>
 *   <li>RobotContainer.updateTuning(): call publish() every loop.</li>
 * </ul>
 */
public class TuningTelemetry {

    // Default rate for the current signals is slow, so raise it to get useful plots
    private static final double CURRENT_SIGNAL_HZ = 50.0;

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

    private final List<StatusSignal<Current>> driveStatorSignals = new ArrayList<>();
    private final List<StatusSignal<Current>> driveSupplySignals = new ArrayList<>();
    private BaseStatusSignal[] allCurrentSignals = new BaseStatusSignal[0];

    public TuningTelemetry(CommandSwerveDrivetrain drivetrain, DrivetrainCurrentLimits currentLimits) {
        this.drivetrain = drivetrain;
        this.currentLimits = currentLimits;
    }

    // =====================================================================
    // SETUP
    // =====================================================================

    /** Starts reading the drive motor currents at a fast rate. Call once, only when tuning. */
    public void startCurrentSignals() {
        List<BaseStatusSignal> allSignals = new ArrayList<>();

        for (var module : drivetrain.getModules()) {
            var statorSignal = module.getDriveMotor().getStatorCurrent();
            var supplySignal = module.getDriveMotor().getSupplyCurrent();

            driveStatorSignals.add(statorSignal);
            driveSupplySignals.add(supplySignal);
            allSignals.add(statorSignal);
            allSignals.add(supplySignal);
        }

        allCurrentSignals = allSignals.toArray(new BaseStatusSignal[0]);
        BaseStatusSignal.setUpdateFrequencyForAll(CURRENT_SIGNAL_HZ, allCurrentSignals);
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
        publishActualSpeeds();
        publishHeading(operatorHeading);
        publishMotorCurrents();

        Telemetry.log("Tune/Out/Battery (V)", RobotController.getBatteryVoltage());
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

    private void publishActualSpeeds() {
        // Same frame as the commanded speeds, so the plots can be compared directly
        ChassisVelocities actual = drivetrain.getState().Velocity;
        Telemetry.log("Tune/Out/Actual X (mps)", actual.vx);
        Telemetry.log("Tune/Out/Actual Y (mps)", actual.vy);
    }

    private void publishHeading(Rotation2d operatorHeading) {
        Telemetry.log("Tune/Out/Heading Target (deg)", headingTargetDegrees);
        Telemetry.log("Tune/Out/Heading Actual (deg)", operatorHeading.getDegrees());
    }

    private void publishMotorCurrents() {
        BaseStatusSignal.refreshAll(allCurrentSignals);

        double totalSupplyAmps = 0.0;
        for (int i = 0; i < driveStatorSignals.size(); i++) {
            double supplyAmps = driveSupplySignals.get(i).getValueAsDouble();
            totalSupplyAmps += supplyAmps;

            Telemetry.log("Tune/Out/Drive" + i + " Stator (A)", driveStatorSignals.get(i).getValueAsDouble());
            Telemetry.log("Tune/Out/Drive" + i + " Supply (A)", supplyAmps);
        }
        Telemetry.log("Tune/Out/Drive Total Supply (A)", totalSupplyAmps);
    }
}