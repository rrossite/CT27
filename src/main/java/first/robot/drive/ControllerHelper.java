package first.robot.drive;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.command2.button.CommandXboxController;

public final class ControllerHelper {
    private ControllerHelper() {}

    /** Right-stick magnitude required before a new heading is selected. Tune for stick feel. */
    private static final double STICK_THRESHOLD = 0.5;
    private static final double QUARTER_TURN = Math.PI / 2.0;

    /** Last selected heading (operator perspective). Null means "not latched yet". */
    private static Rotation2d latchedHeading = null;

    /**
     * Applies a deadband and a blended cubic/linear response curve to a joystick axis.
     *
     * @param input    Raw joystick value (-1.0 to 1.0)
     * @param deadband Inputs with a magnitude below this are treated as 0.0
     * @param blend    Cubic blend factor (0.0 = fully linear, 1.0 = fully cubic)
     * @return Shaped output (-1.0 to 1.0)
     */
    public static double modifyAxis(double input, double deadband, double blend) {
        double x = MathUtil.applyDeadband(input, deadband);
        return blend * x * x * x + (1.0 - blend) * x;
    }
   
    /**
     * Shapes both axes of one stick together.
     *
     * @return Shaped stick position with a length of at most 1.0
     */
    public static Translation2d shapeStick(double x, double y, double deadband, double blend) {
        double magnitude = Math.hypot(x, y);
        if (magnitude == 0.0) {
            return new Translation2d();
        }

        // Limit the combined push so diagonals are never faster than straight ahead
        double limitedMagnitude = Math.min(magnitude, 1.0);
        double shapedMagnitude = modifyAxis(limitedMagnitude, deadband, blend);

        // Keep the driver's direction and change only the strength
        return new Translation2d(x / magnitude * shapedMagnitude, y / magnitude * shapedMagnitude);
    }

    /**
     * Right-stick heading snapped to 0/90/180/270 degrees.
     * <p>
     * While the stick is pushed past the threshold, the heading follows the stick. When the stick
     * is centered, the last heading is held. If nothing has been latched yet, the current heading
     * is snapped to the nearest cardinal direction.
     *
     * @param controller     Controller whose right stick selects the heading
     * @param currentHeading Robot heading in the <b>operator perspective</b> frame (only used to
     *                       seed the latch)
     * @return Target heading in the operator perspective frame
     */
    public static Rotation2d getCardinalHeading(CommandXboxController controller, Rotation2d currentHeading) {
        // Joystick: -Y is up (forward), -X is left. Field/WPILib: +X forward, +Y left.
        double xForward = -controller.getRightY();
        double yLeft = -controller.getRightX();

        if (Math.hypot(xForward, yLeft) >= STICK_THRESHOLD) {
            latchedHeading = snapToCardinal(Math.atan2(yLeft, xForward));
        } else if (latchedHeading == null) {
            latchedHeading = snapToCardinal(currentHeading.getRadians());
        }
        return latchedHeading;
    }

    /** Clears the latch so the next use re-seeds from the robot's current heading. */
    public static void resetLatchedHeading() {
        latchedHeading = null;
    }

    private static Rotation2d snapToCardinal(double radians) {
        return Rotation2d.fromRadians(Math.round(radians / QUARTER_TURN) * QUARTER_TURN);
    }
}