package first.robot.drive;

import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

public class SwerveTelemetry {
    private static final double DRAWING_PERIOD_SECONDS = 0.02;
    private double lastDrawingTimestamp = 0.0;

    /* Table for swerve telemetry publishing */
    private final TelemetryTable swerveTelem = Telemetry.getTable("Swerve");

    /* Robot pose on a field */
    private final Field2d field = new Field2d();

    /** Accepts the swerve drive state and telemeterizes it to SignalLogger and Telemetry. */
    public void telemeterize(SwerveDriveState state) {
        // SignalLogger wants the age of the data, not the time it was measured
        double latencySeconds = Utils.getCurrentTimeSeconds() - state.Timestamp;
        SignalLogger.writeStruct("DriveState", state.getStruct(), state, latencySeconds);

        /* Also telemeterize the swerve drive state */
        swerveTelem.log("DriveState", state, state.getStruct());

        // Dashboard drawings are only for people, so they don't need the full odometry rate
        if (state.Timestamp - lastDrawingTimestamp >= DRAWING_PERIOD_SECONDS) {
            lastDrawingTimestamp = state.Timestamp;
            publishField(state);
        }
    }

    private void publishField(SwerveDriveState state) {
        field.setRobotPose(state.Pose);
        swerveTelem.log("Pose", field);
    }
}
