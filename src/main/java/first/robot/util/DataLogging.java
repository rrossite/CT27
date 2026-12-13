package first.robot.util;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.DataLogManager;

import com.ctre.phoenix6.SignalLogger;

/**
 * Starts the two log files we keep. Both go to a USB drive if one is plugged in,
 * otherwise to the Systemcore's own storage.
 * <ul>
 *   <li>.wpilog: everything published to NetworkTables, console output, and Driver Station data</li>
 *   <li>.hoot: every CTRE device signal, plus the values we write with SignalLogger</li>
 * </ul>
 */
public final class DataLogging {
    private DataLogging() {}

    /** Call once, first thing in the Robot constructor, so startup errors are captured too. */
    public static void start() {
        DataLogManager.start();

        // Enable state and joysticks are not in NetworkTables, so they must be added separately
        DriverStation.startDataLog(DataLogManager.getLog());

        // Stated here so match logging never depends on someone remembering a default
        SignalLogger.enableAutoLogging(true);
    }
}
