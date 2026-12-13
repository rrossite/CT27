package first.robot.drive;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.util.Tunable;

/**
 * How the driver's joysticks turn into robot motion in teleop: stick shaping, speed limits,
 * acceleration limiting, heading lock, and the slow-mode and nudge buttons.
 *
 * <p>The values that control the "feel" are Tunables, editable on the dashboard under "Tune/"
 * when Robot.TUNING is true. Stick shaping lives in ControllerHelper and acceleration limiting
 * lives in VectorSlewLimiter.
 *
 * <p>How to use it:
 * <ul>
 *   <li>Default drive command: drivetrain.setDefaultCommand(teleopDriveStyle.driveCommand())</li>
 *   <li>D-pad creep: teleopDriveStyle.nudgeCommand(x, y)</li>
 *   <li>Robot.TUNING only: call applyChangedTunables() every loop.</li>
 * </ul>
 */
public class TeleopDriveStyle {

    private final CommandSwerveDrivetrain drivetrain;
    private final CommandXboxController driverController;
    private final TuningTelemetry tuningTelemetry;

    /** Theoretical top speed at 12 V. The "Speed Scale" tunable multiplies this. */
    private final double fullSpeedMetersPerSec;

    // =====================================================================
    // TUNABLES - editable on the dashboard under "Tune/" when Robot.TUNING is true
    // Once you find good values, copy them back into the defaults here.
    // =====================================================================
    private final Tunable speedScale = new Tunable("Tune/Speed Scale", 1.0, 0.1, 1.0);
    private final Tunable maxRotationRps = new Tunable("Tune/Max Rot Rate (rot per s)", 1.2, 0.1, 2.0); // Adjust for robot CoG to prevent tipping
    private final Tunable slewRate = new Tunable("Tune/Slew Rate (mps2)", 14.0, 1.0, 100.0); // Start at 14 based on theoretical wheel friction
    private final Tunable leftDeadband = new Tunable("Tune/Deadband Left", 0.01, 0.0, 0.5);
    private final Tunable rightDeadband = new Tunable("Tune/Deadband Right", 0.01, 0.0, 0.5);
    private final Tunable leftBlend = new Tunable("Tune/Cubic Blend Left", 0.7, 0.0, 1.0);   // 0 = linear, 1 = cubic
    private final Tunable rightBlend = new Tunable("Tune/Cubic Blend Right", 0.6, 0.0, 1.0);
    private final Tunable nudgeSpeed = new Tunable("Tune/Nudge Speed (mps)", 0.5, 0.0, 2.0);
    private final Tunable slowModeScale = new Tunable("Tune/Slow Mode Scale", 0.2, 0.05, 1.0);

    // Heading PID:
    //  kP: raise in steps (1-2-4-6-8) until the turn is quick with small overshoot and no oscillation.
    //  kI: keep at 0.
    //  kD: add slowly (0.05-0.1-0.2-0.4) to damp overshoot.
    private final Tunable headingP = new Tunable("Tune/Heading kP", 8.0, 0.0, 30.0);
    private final Tunable headingD = new Tunable("Tune/Heading kD", 0.3, 0.0, 5.0);

    // =====================================================================
    // SWERVE REQUESTS - Pre-configured drive request templates
    // =====================================================================
    // CTRE deadband is disabled on purpose; deadbanding happens in ControllerHelper.modifyAxis().
    private final SwerveRequest.FieldCentric freeRotationRequest = new SwerveRequest.FieldCentric()
            .withDeadband(0).withRotationalDeadband(0)
            .withDriveRequestType(DriveRequestType.Velocity); // Change Velocity to OpenLoopVoltage to test open loop voltage control
    private final SwerveRequest.FieldCentricFacingAngle headingLockRequest = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(0)
            .withDriveRequestType(DriveRequestType.Velocity); // Change Velocity to OpenLoopVoltage to test open loop voltage control
    private final SwerveRequest.RobotCentric nudgeRequest = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.Velocity); // Change Velocity to OpenLoopVoltage to test open loop voltage control

    private final PhoenixPIDController headingController =
            new PhoenixPIDController(headingP.get(), 0.0, headingD.get());

    private final VectorSlewLimiter slewLimiter = new VectorSlewLimiter(slewRate.get());

    public TeleopDriveStyle(
            CommandSwerveDrivetrain drivetrain,
            CommandXboxController driverController,
            TuningTelemetry tuningTelemetry,
            double fullSpeedMetersPerSec) {
        this.drivetrain = drivetrain;
        this.driverController = driverController;
        this.tuningTelemetry = tuningTelemetry;
        this.fullSpeedMetersPerSec = fullSpeedMetersPerSec;

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingLockRequest.HeadingController = headingController;
    }

    // =====================================================================
    // PUBLIC API
    // =====================================================================

    /** The command that drives the robot from the joysticks. Use it as the drivetrain default command. */
    public Command driveCommand() {
        return drivetrain.applyRequest(this::buildDriveRequest)
                .beforeStarting(this::resetSlewLimiterToCurrentSpeed)
                .withName("TeleopDrive"); // names show up in the logs
    }

    private void resetSlewLimiterToCurrentSpeed() {
        ChassisVelocities robotVelocity = drivetrain.getState().Velocity;

        // Measured speed is robot-relative, but the limiter works in the driver's frame.
        // Starting from it avoids a sudden slowdown when another drive command ends while moving.
        Translation2d driverVelocity = new Translation2d(robotVelocity.vx, robotVelocity.vy)
                .rotateBy(operatorHeading());

        slewLimiter.reset(driverVelocity.getX(), driverVelocity.getY());
    }

    /** Slow robot-centric creep. Positive Y is robot-left. */
    public Command nudgeCommand(double xDirection, double yDirection) {
        return drivetrain.applyRequest(() -> {
            double speed = nudgeSpeed.get();
            return nudgeRequest.withVelocityX(xDirection * speed).withVelocityY(yDirection * speed);
        }).withName("Nudge");
    }

    /** Robot heading expressed in the operator-perspective frame (what TargetDirection uses). */
    public Rotation2d operatorHeading() {
        return drivetrain.getState().Pose.getRotation().minus(drivetrain.getOperatorForwardDirection());
    }

    /**
     * The heading-lock request. DriveToPoseCommands uses the same request, so the heading PID
     * gains tuned here apply there too.
     */
    public SwerveRequest.FieldCentricFacingAngle getHeadingRequest() {
        return headingLockRequest;
    }

    /** Call every loop while tuning. Pushes edited slew rate and heading PID values into the live objects. */
    public void applyChangedTunables() {
        if (slewRate.hasChanged()) {
            slewLimiter.setRate(slewRate.get());
        }

        // Single | (not ||) on purpose: hasChanged() clears its flag, so both must be asked
        boolean headingGainsChanged = headingP.hasChanged() | headingD.hasChanged();
        if (headingGainsChanged) {
            headingController.setPID(headingP.get(), 0.0, headingD.get());
        }
    }

    // =====================================================================
    // BUILDING THE DRIVE REQUEST
    // =====================================================================

    private SwerveRequest buildDriveRequest() {
        double maxSpeed = fullSpeedMetersPerSec * speedScale.get();
        double maxAngularRate = RotationsPerSecond.of(maxRotationRps.get()).in(RadiansPerSecond);
        double scaler = driverController.rightTrigger().getAsBoolean() ? slowModeScale.get() : 1.0;

        Translation2d stick = ControllerHelper.shapeStick(
                -driverController.getLeftY(), -driverController.getLeftX(), leftDeadband.get(), leftBlend.get());
        double rawX = stick.getX() * maxSpeed * scaler;
        double rawY = stick.getY() * maxSpeed * scaler;
        slewLimiter.calculate(rawX, rawY);
        double slewedX = slewLimiter.getX();
        double slewedY = slewLimiter.getY();
        tuningTelemetry.recordDriveCommand(rawX, rawY, slewedX, slewedY);

        Rotation2d heading = operatorHeading();

        if (driverController.rightBumper().getAsBoolean()) {
            return buildHeadingLockRequest(slewedX, slewedY, maxAngularRate, heading);
        }

        tuningTelemetry.recordHeadingTarget(heading.getDegrees()); // keeps the heading plot flat when not locked
        double rotationalRate = ControllerHelper.modifyAxis(driverController.getRightX(), rightDeadband.get(), rightBlend.get())
                * maxAngularRate * scaler * -1; // invert to match field-centric frame
        return freeRotationRequest
                .withVelocityX(slewedX)
                .withVelocityY(slewedY)
                .withRotationalRate(rotationalRate);
    }

    /** Driver translates freely while the right stick picks a 0/90/180/270 degree heading to hold. */
    private SwerveRequest buildHeadingLockRequest(double slewedX, double slewedY, double maxAngularRate, Rotation2d heading) {
        Rotation2d target = ControllerHelper.getCardinalHeading(driverController, heading);
        tuningTelemetry.recordHeadingTarget(target.getDegrees());

        return headingLockRequest
                .withMaxAbsRotationalRate(maxAngularRate)
                .withVelocityX(slewedX)
                .withVelocityY(slewedY)
                .withTargetDirection(target);
    }
}