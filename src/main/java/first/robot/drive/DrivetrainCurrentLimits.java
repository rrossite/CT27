package first.robot.drive;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;

import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.util.Tunable;

/**
 * Owns the current limits for every drive and steer motor on the swerve drivetrain.
 *
 * <p>Limits are written once at startup. While Robot.TUNING is true they can be edited on the
 * dashboard under "Tune/". An edit is written to the motors the next time the robot is DISABLED,
 * because CTRE configuration writes are slow and must not happen while driving.
 *
 * <p>How to use it:
 * <ul>
 *   <li>RobotContainer constructor: call applyNow() once.</li>
 *   <li>Robot.disabledPeriodic(): call applyPendingChanges() every loop.</li>
 * </ul>
 */
public class DrivetrainCurrentLimits {

    private static final int APPLY_ATTEMPTS = 3;
    private static final double CONFIG_TIMEOUT_SEC = 0.1;
    private static final double LIMIT_TOLERANCE = 0.01;
    private static final double RETRY_DELAY_SECONDS = 5.0;

    private final CommandSwerveDrivetrain drivetrain;

    private final LimitSet driveLimits = new LimitSet(
        new Tunable("Tune/Drive Supply Limit (A)", 40.0, 10.0, 80.0),             // caps battery draw
        new Tunable("Tune/Drive Supply Lower Limit (A)", 30.0, 10.0, 80.0),       // continuous supply limit after threshold
        new Tunable("Tune/Drive Supply Lower Time (s)", 0.5, 0.0, 3.0),           // time allowed at peak supply before step-down
        new Tunable("Tune/Drive Stator Limit (A)", 80.0, 20.0, 120.0));           // caps torque / wheel slip

    private final LimitSet steerLimits = new LimitSet(
        new Tunable("Tune/Steer Supply Limit (A)", 20.0, 5.0, 40.0),
        new Tunable("Tune/Steer Supply Lower Limit (A)", 20.0, 5.0, 50.0),        // set equal to peak if no drop desired
        new Tunable("Tune/Steer Supply Lower Time (s)", 0.0, 0.0, 2.0),
        new Tunable("Tune/Steer Stator Limit (A)", 40.0, 10.0, 80.0));

    /** True when the motors may not match the tunables (an edit is waiting, or the last write failed). */
    private boolean updatePending = false;

    private final Timer timeSinceLastWrite = new Timer();

    public DrivetrainCurrentLimits(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    // =====================================================================
    // PUBLIC API
    // =====================================================================

    /** Writes the limits to the motors right now. Call once from the RobotContainer constructor. */
    public void applyNow() {
        // Any edit made before this point is included in this write, so it is not "pending" anymore
        driveLimits.anyTunableChanged();
        steerLimits.anyTunableChanged();

        boolean allSuccessful = writeLimitsToAllModules();

        // If the write failed, keep trying from disabledPeriodic
        updatePending = !allSuccessful;
        timeSinceLastWrite.restart();
    }

    /**
     * Call every loop from Robot.disabledPeriodic().
     * Writes to the motors only if a tunable was edited, or an earlier write failed.
     */
    public void applyPendingChanges() {
        boolean driveEdited = driveLimits.anyTunableChanged();
        boolean steerEdited = steerLimits.anyTunableChanged();

        boolean hasNewEdit = driveEdited || steerEdited;
        if (hasNewEdit) {
            updatePending = true;
        }

        // A write to a missing motor blocks the robot loop, so failed writes are not retried every loop
        boolean isRetryDue = timeSinceLastWrite.hasElapsed(RETRY_DELAY_SECONDS);

        if (updatePending && (hasNewEdit || isRetryDue)) {
            applyNow();
        }
    }

    /** Publishes what is applied to the motors, for the "Tune/Out/" plots. */
    public void logTelemetry() {
        Telemetry.log("Tune/Out/Current Limits Pending", updatePending);
        Telemetry.log("Tune/Out/Drive Supply Applied (A)", driveLimits.appliedSupplyAmps);
        Telemetry.log("Tune/Out/Drive Stator Applied (A)", driveLimits.appliedStatorAmps);
        Telemetry.log("Tune/Out/Steer Supply Applied (A)", steerLimits.appliedSupplyAmps);
        Telemetry.log("Tune/Out/Steer Stator Applied (A)", steerLimits.appliedStatorAmps);
    }

    // =====================================================================
    // WRITING TO THE MOTORS
    // =====================================================================

    /**
     * Overwrites the current limits on every drive and steer motor. The drivetrain constructor has
     * already applied the TunerConstants values by the time this runs, so the values here always win.
     */
    private boolean writeLimitsToAllModules() {
        CurrentLimitsConfigs driveConfig = driveLimits.buildConfig();
        CurrentLimitsConfigs steerConfig = steerLimits.buildConfig();

        boolean allSuccessful = true;
        int moduleNumber = 0;

        for (var module : drivetrain.getModules()) {
            boolean driveOk = applyAndVerify(module.getDriveMotor(), driveConfig, "Module " + moduleNumber + " drive");
            boolean steerOk = applyAndVerify(module.getSteerMotor(), steerConfig, "Module " + moduleNumber + " steer");

            if (!driveOk || !steerOk) {
                allSuccessful = false;
            }
            moduleNumber++;
        }

        if (allSuccessful) {
            driveLimits.rememberAppliedValues();
            steerLimits.rememberAppliedValues();
        }
        return allSuccessful;
    }

    /** Writes the limits, reads them back, and retries, because a CAN write can silently fail. */
    private static boolean applyAndVerify(TalonFX motor, CurrentLimitsConfigs wanted, String motorName) {
        for (int attempt = 1; attempt <= APPLY_ATTEMPTS; attempt++) {
            StatusCode writeStatus = motor.getConfigurator().apply(wanted, CONFIG_TIMEOUT_SEC);

            CurrentLimitsConfigs actual = new CurrentLimitsConfigs();
            StatusCode readStatus = motor.getConfigurator().refresh(actual, CONFIG_TIMEOUT_SEC);

            if (writeStatus.isOK() && readStatus.isOK() && limitsMatch(wanted, actual)) {
                return true;
            }

            DriverStationErrors.reportWarning(
                motorName + " current limits not confirmed (attempt "
                    + attempt + "/" + APPLY_ATTEMPTS
                    + "): write=" + writeStatus
                    + ", read=" + readStatus,
                false);
        }

        DriverStationErrors.reportError(
            motorName + " current limits FAILED to apply after " + APPLY_ATTEMPTS + " attempts",
            false);
        return false;
    }

    private static boolean limitsMatch(CurrentLimitsConfigs a, CurrentLimitsConfigs b) {
        return a.SupplyCurrentLimitEnable == b.SupplyCurrentLimitEnable
                && a.StatorCurrentLimitEnable == b.StatorCurrentLimitEnable
                && Math.abs(a.SupplyCurrentLimit - b.SupplyCurrentLimit) < LIMIT_TOLERANCE
                && Math.abs(a.SupplyCurrentLowerLimit - b.SupplyCurrentLowerLimit) < LIMIT_TOLERANCE
                && Math.abs(a.SupplyCurrentLowerTime - b.SupplyCurrentLowerTime) < LIMIT_TOLERANCE
                && Math.abs(a.StatorCurrentLimit - b.StatorCurrentLimit) < LIMIT_TOLERANCE;
    }

    // =====================================================================
    // ONE GROUP OF LIMITS (used once for drive motors, once for steer motors)
    // =====================================================================

    private static class LimitSet {
        private final Tunable supplyAmps;
        private final Tunable supplyLowerAmps;
        private final Tunable supplyLowerTimeSec;
        private final Tunable statorAmps;

        // Last values confirmed on the motors. NaN until the first successful write.
        private double appliedSupplyAmps = Double.NaN;
        private double appliedStatorAmps = Double.NaN;

        LimitSet(Tunable supplyAmps, Tunable supplyLowerAmps, Tunable supplyLowerTimeSec, Tunable statorAmps) {
            this.supplyAmps = supplyAmps;
            this.supplyLowerAmps = supplyLowerAmps;
            this.supplyLowerTimeSec = supplyLowerTimeSec;
            this.statorAmps = statorAmps;
        }

        CurrentLimitsConfigs buildConfig() {
            return new CurrentLimitsConfigs()
                .withSupplyCurrentLimit(supplyAmps.get())
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLowerLimit(supplyLowerAmps.get())
                .withSupplyCurrentLowerTime(supplyLowerTimeSec.get())
                .withStatorCurrentLimit(statorAmps.get())
                .withStatorCurrentLimitEnable(true);
        }

        boolean anyTunableChanged() {
            // Single | (not ||) on purpose: hasChanged() clears its flag, so every tunable must be asked
            return supplyAmps.hasChanged()
                | supplyLowerAmps.hasChanged()
                | supplyLowerTimeSec.hasChanged()
                | statorAmps.hasChanged();
        }

        void rememberAppliedValues() {
            appliedSupplyAmps = supplyAmps.get();
            appliedStatorAmps = statorAmps.get();
        }
    }
}