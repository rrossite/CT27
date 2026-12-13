package first.robot.util;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.can.CANStatus;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Current;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;

import first.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Publishes the values we need to explain what went wrong in a match, under "Robot/".
 * Unlike TuningTelemetry, this also runs at competition.
 */
public class RobotHealthTelemetry {
    // Must match TunerConstants.kCANBus
    private static final CANPort DRIVETRAIN_CAN_PORT = CANPort.CAN_S2;

    // The default current update rate is too slow to show short spikes
    private static final double CURRENT_SIGNAL_HZ = 50.0;

    // Same order as TunerConstants.createDrivetrain()
    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

    private final TelemetryTable robotTable = Telemetry.getTable("Robot");

    private final List<StatusSignal<Current>> driveStatorSignals = new ArrayList<>();
    private final List<StatusSignal<Current>> driveSupplySignals = new ArrayList<>();
    private final BaseStatusSignal[] allCurrentSignals;

    public RobotHealthTelemetry(CommandSwerveDrivetrain drivetrain) {
        List<BaseStatusSignal> allSignals = new ArrayList<>();

        for (var module : drivetrain.getModules()) {
            StatusSignal<Current> statorSignal = module.getDriveMotor().getStatorCurrent();
            StatusSignal<Current> supplySignal = module.getDriveMotor().getSupplyCurrent();

            driveStatorSignals.add(statorSignal);
            driveSupplySignals.add(supplySignal);
            allSignals.add(statorSignal);
            allSignals.add(supplySignal);
        }

        allCurrentSignals = allSignals.toArray(new BaseStatusSignal[0]);
        BaseStatusSignal.setUpdateFrequencyForAll(CURRENT_SIGNAL_HZ, allCurrentSignals);
    }

    /** Call every loop. */
    public void publish() {
        publishPower();
        publishCanBus();
        publishDriveCurrents();

        // Shows which commands were running when something happened
        Telemetry.log("Commands", CommandScheduler.getInstance());
    }

    private void publishPower() {
        robotTable.log("Battery (V)", RobotController.getBatteryVoltage());
        robotTable.log("Browned Out", RobotController.isBrownedOut());
        robotTable.log("CPU Temp (C)", RobotController.getCPUTemp());
        robotTable.log("Comms Disable Count", RobotController.getCommsDisableCount());
    }

    private void publishCanBus() {
        CANStatus status = RobotController.getCANStatus(DRIVETRAIN_CAN_PORT);

        robotTable.log("CAN/Utilization", status.percentBusUtilization);
        robotTable.log("CAN/Bus Off Count", status.busOffCount);
        robotTable.log("CAN/TX Full Count", status.txFullCount);
        robotTable.log("CAN/Receive Errors", status.receiveErrorCount);
        robotTable.log("CAN/Transmit Errors", status.transmitErrorCount);
    }

    private void publishDriveCurrents() {
        BaseStatusSignal.refreshAll(allCurrentSignals);

        double totalSupplyAmps = 0.0;
        for (int i = 0; i < driveStatorSignals.size(); i++) {
            double statorAmps = driveStatorSignals.get(i).getValueAsDouble();
            double supplyAmps = driveSupplySignals.get(i).getValueAsDouble();
            totalSupplyAmps += supplyAmps;

            robotTable.log("Drive " + MODULE_NAMES[i] + "/Stator (A)", statorAmps);
            robotTable.log("Drive " + MODULE_NAMES[i] + "/Supply (A)", supplyAmps);
        }
        robotTable.log("Drive Total Supply (A)", totalSupplyAmps);
    }
}
