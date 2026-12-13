package first.robot.drive;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule;

import first.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Publishes everything about each swerve module under "Swerve/Modules/FL", "FR", "BL" and "BR",
 * so one module can be checked without searching several places. Runs at competition too.
 */
public class ModuleTelemetry {
    // Same order as TunerConstants.createDrivetrain()
    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

    // The default current update rate is too slow to show short spikes
    private static final double FAST_SIGNAL_HZ = 50.0;

    private final CommandSwerveDrivetrain drivetrain;
    private final List<ModuleSignals> modules = new ArrayList<>();
    private final BaseStatusSignal[] allSignals;

    public ModuleTelemetry(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;

        List<BaseStatusSignal> signals = new ArrayList<>();
        List<BaseStatusSignal> fastSignals = new ArrayList<>();

        var swerveModules = drivetrain.getModules();
        for (int i = 0; i < swerveModules.length; i++) {
            ModuleSignals module = new ModuleSignals(MODULE_NAMES[i], swerveModules[i]);
            modules.add(module);
            signals.addAll(module.allSignals());
            fastSignals.addAll(module.fastSignals());
        }

        allSignals = signals.toArray(new BaseStatusSignal[0]);
        BaseStatusSignal.setUpdateFrequencyForAll(FAST_SIGNAL_HZ, fastSignals.toArray(new BaseStatusSignal[0]));
    }

    /** Call every loop. */
    public void publish() {
        BaseStatusSignal.refreshAll(allSignals);

        double totalSupplyAmps = 0.0;
        for (ModuleSignals module : modules) {
            module.publishSensors();
            totalSupplyAmps += module.supplyAmps();
        }
        Telemetry.log("Swerve/TotalSupplyCurrent (A)", totalSupplyAmps);

        publishMotion(drivetrain.getState());
    }

    private void publishMotion(SwerveDriveState state) {
        // The arrays stay empty until the odometry thread has run once
        if (state.ModuleVelocities == null || state.ModuleTargets == null) {
            return;
        }

        for (int i = 0; i < modules.size(); i++) {
            modules.get(i).publishMotion(state.ModuleVelocities[i], state.ModuleTargets[i]);
        }
    }

    /** The CAN signals and devices belonging to one module. */
    private static class ModuleSignals {
        private final TelemetryTable table;

        private final TalonFX driveMotor;
        private final TalonFX steerMotor;
        private final CANcoder cancoder;

        private final StatusSignal<?> driveStatorCurrent;
        private final StatusSignal<?> driveSupplyCurrent;
        private final StatusSignal<?> driveVoltage;
        private final StatusSignal<?> driveTemperature;
        private final StatusSignal<?> driveFaults;

        private final StatusSignal<?> steerStatorCurrent;
        private final StatusSignal<?> steerSupplyCurrent;
        private final StatusSignal<?> steerVoltage;
        private final StatusSignal<?> steerTemperature;
        private final StatusSignal<?> steerFaults;

        private final StatusSignal<?> cancoderPosition;
        private final StatusSignal<?> cancoderFaults;

        ModuleSignals(String moduleName, SwerveModule<TalonFX, TalonFX, CANcoder> module) {
            table = Telemetry.getTable("Swerve/Modules/" + moduleName);

            driveMotor = module.getDriveMotor();
            steerMotor = module.getSteerMotor();
            cancoder = module.getEncoder();

            driveStatorCurrent = driveMotor.getStatorCurrent();
            driveSupplyCurrent = driveMotor.getSupplyCurrent();
            driveVoltage = driveMotor.getMotorVoltage();
            driveTemperature = driveMotor.getDeviceTemp();
            driveFaults = driveMotor.getFaultField();

            steerStatorCurrent = steerMotor.getStatorCurrent();
            steerSupplyCurrent = steerMotor.getSupplyCurrent();
            steerVoltage = steerMotor.getMotorVoltage();
            steerTemperature = steerMotor.getDeviceTemp();
            steerFaults = steerMotor.getFaultField();

            cancoderPosition = cancoder.getAbsolutePosition();
            cancoderFaults = cancoder.getFaultField();
        }

        /** Signals that change quickly and need a fast update rate. */
        List<BaseStatusSignal> fastSignals() {
            return List.of(
                driveStatorCurrent, driveSupplyCurrent, driveVoltage,
                steerStatorCurrent, steerSupplyCurrent, steerVoltage);
        }

        List<BaseStatusSignal> allSignals() {
            List<BaseStatusSignal> signals = new ArrayList<>(fastSignals());
            signals.addAll(List.of(
                driveTemperature, driveFaults,
                steerTemperature, steerFaults,
                cancoderPosition, cancoderFaults));
            return signals;
        }

        double supplyAmps() {
            return driveSupplyCurrent.getValueAsDouble() + steerSupplyCurrent.getValueAsDouble();
        }

        void publishSensors() {
            table.log("DriveStatorCurrent (A)", driveStatorCurrent.getValueAsDouble());
            table.log("DriveSupplyCurrent (A)", driveSupplyCurrent.getValueAsDouble());
            table.log("DriveVoltage (V)", driveVoltage.getValueAsDouble());
            table.log("DriveTemp (C)", driveTemperature.getValueAsDouble());
            table.log("DriveFaultBits", driveFaults.getValueAsDouble());
            table.log("DriveConnected", driveMotor.isConnected());

            table.log("SteerStatorCurrent (A)", steerStatorCurrent.getValueAsDouble());
            table.log("SteerSupplyCurrent (A)", steerSupplyCurrent.getValueAsDouble());
            table.log("SteerVoltage (V)", steerVoltage.getValueAsDouble());
            table.log("SteerTemp (C)", steerTemperature.getValueAsDouble());
            table.log("SteerFaultBits", steerFaults.getValueAsDouble());
            table.log("SteerConnected", steerMotor.isConnected());

            // CTRE reports rotations; degrees is easier to compare with the steer angle
            table.log("CancoderAngle (deg)", cancoderPosition.getValueAsDouble() * 360.0);
            table.log("CancoderFaultBits", cancoderFaults.getValueAsDouble());
            table.log("CancoderConnected", cancoder.isConnected());
        }

        void publishMotion(SwerveModuleVelocity measured, SwerveModuleVelocity target) {
            table.log("SteerAngle (deg)", measured.angle.getDegrees());
            table.log("SteerAngleTarget (deg)", target.angle.getDegrees());
            table.log("DriveVelocity (mps)", measured.velocity);
            table.log("DriveVelocityTarget (mps)", target.velocity);
        }
    }
}
