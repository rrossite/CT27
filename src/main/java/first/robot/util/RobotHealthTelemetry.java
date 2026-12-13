package first.robot.util;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.can.CANStatus;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Publishes the health of the whole robot under "Robot/", plus the running commands.
 * Unlike TuningTelemetry, this also runs at competition.
 */
public class RobotHealthTelemetry {
    // Must match TunerConstants.kCANBus
    private static final CANPort DRIVETRAIN_CAN_PORT = CANPort.CAN_S2;

    private final TelemetryTable robotTable = Telemetry.getTable("Robot");

    /** Call every loop. */
    public void publish() {
        publishPower();
        publishCanBus();

        // Shows which commands were running when something happened
        Telemetry.log("Commands", CommandScheduler.getInstance());
    }

    private void publishPower() {
        robotTable.log("BatteryVoltage (V)", RobotController.getBatteryVoltage());
        robotTable.log("BrownedOut", RobotController.isBrownedOut());
        robotTable.log("CpuTemp (C)", RobotController.getCPUTemp());
        robotTable.log("CommsDisableCount", RobotController.getCommsDisableCount());
    }

    private void publishCanBus() {
        CANStatus status = RobotController.getCANStatus(DRIVETRAIN_CAN_PORT);

        robotTable.log("CAN/Utilization", status.percentBusUtilization);
        robotTable.log("CAN/BusOffCount", status.busOffCount);
        robotTable.log("CAN/TxFullCount", status.txFullCount);
        robotTable.log("CAN/ReceiveErrorCount", status.receiveErrorCount);
        robotTable.log("CAN/TransmitErrorCount", status.transmitErrorCount);
    }
}
