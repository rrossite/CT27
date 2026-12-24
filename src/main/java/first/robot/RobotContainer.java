package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.Set;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;

import first.robot.drive.ControllerHelper;
import first.robot.drive.DriveToPoseCommands;
import first.robot.drive.DrivetrainCurrentLimits;
import first.robot.drive.GyroTelemetry;
import first.robot.drive.ModuleTelemetry;
import first.robot.drive.SwerveTelemetry;
import first.robot.drive.TeleopDriveStyle;
import first.robot.drive.TuningTelemetry;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.subsystems.LEDSubsystem;
import first.robot.subsystems.VisionSubsystem;
import first.robot.util.RobotHealthTelemetry;

/**
 * Creates the robot's parts and connects them together. Read it top to bottom:
 * <ol>
 *   <li>Constants and fields: the controllers, subsystems and helpers.</li>
 *   <li>Constructor: the startup steps, in order.</li>
 *   <li>Button bindings: which button runs which command.</li>
 *   <li>Autonomous: the auto chooser.</li>
 *   <li>Methods that Robot.java calls every loop.</li>
 *   <li>Simulation-only code.</li>
 * </ol>
 *
 * <p>Tunables live next to the code they tune, all under "Tune/" on the dashboard:
 * driving feel and heading PID are in TeleopDriveStyle, current limits are in DrivetrainCurrentLimits.
 */
public class RobotContainer {

    // =====================================================================
    // CONSTANTS
    // =====================================================================
    /** Theoretical top speed at 12 V. The "Speed Scale" tunable multiplies this. */
    private static final double FULL_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

    /** The endgame LED alert starts when this many seconds of the match remain. */
    private static final double ENDGAME_ALERT_SECONDS = 15.0;

    // =====================================================================
    // CONTROLLERS
    // =====================================================================
    private final CommandXboxController controllerDriver = new CommandXboxController(0);
    private final CommandXboxController controllerOperator = new CommandXboxController(1);

    // =====================================================================
    // SUBSYSTEMS
    // =====================================================================
    // Order matters here: each line may use the ones above it.
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final LEDSubsystem leds = new LEDSubsystem();

    // The vision subsystem is not used again after this line. The command scheduler
    // runs its periodic() method for us, and it sends measurements to the drivetrain.
    @SuppressWarnings("unused")
    private final VisionSubsystem vision = new VisionSubsystem(
            drivetrain::addVisionMeasurement,
            () -> drivetrain.getState().Pose,
            () -> drivetrain.getState().Velocity);

    // =====================================================================
    // DRIVING HELPERS
    // =====================================================================
    private final DrivetrainCurrentLimits currentLimits = new DrivetrainCurrentLimits(drivetrain);
    private final TuningTelemetry tuningTelemetry = new TuningTelemetry(drivetrain, currentLimits);
    private final TeleopDriveStyle teleopDriveStyle =
            new TeleopDriveStyle(drivetrain, controllerDriver, tuningTelemetry, FULL_SPEED);
    private final DriveToPoseCommands driveToPose =
            new DriveToPoseCommands(drivetrain, teleopDriveStyle.getHeadingRequest());

    // Swerve requests that are used by more than one binding
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    // =====================================================================
    // LOGGING
    // =====================================================================
    private final SwerveTelemetry swerveTelemetry = new SwerveTelemetry();
    private final RobotHealthTelemetry healthTelemetry = new RobotHealthTelemetry();
    private final ModuleTelemetry moduleTelemetry = new ModuleTelemetry(drivetrain);
    private final GyroTelemetry gyroTelemetry = new GyroTelemetry(drivetrain);

    // =====================================================================
    // DASHBOARD CHOOSERS
    // =====================================================================
    private final Selectable<Command> autoChooser;
    private final Selectable<CommandSwerveDrivetrain.SysIdMode> sysIdChooser = new Selectable<>();

    // =====================================================================
    // CONSTRUCTOR - the startup steps, in order
    // =====================================================================
    public RobotContainer() {
        // Autonomous. Named commands must be registered BEFORE the chooser loads the autos.
        registerNamedCommands();
        Targets.validateSpots(); // a wrong tag ID would otherwise fail silently
        autoChooser = AutoBuilder.buildAutoChooser("None");
        Tunables.publish("Auto Mode", autoChooser);

        // Buttons
        configureDriveBindings();
        configureOperatorBindings();
        configureLEDBindings();
        configureDisabledIdle();
        configureButtonPrinter();
        if (Robot.TUNING) {
            configureTuningBindings();
        }

        // Logging
        drivetrain.registerTelemetry(swerveTelemetry::telemeterize);

        // One-time startup work
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand()); // avoids Java pauses on first path
        currentLimits.applyNow();

        if (RobotBase.isSimulation()) {
            setupSimulation();
        }
    }

    // =====================================================================
    // BUTTON BINDINGS
    // =====================================================================
    private void configureDriveBindings() {
        drivetrain.setDefaultCommand(teleopDriveStyle.driveCommand());

        // Release the heading latch once when the heading-lock bumper is let go,
        // so the next press re-seeds from the robot's current heading
        controllerDriver.rightBumper().onFalse(Commands.runOnce(ControllerHelper::resetLatchedHeading));

        controllerDriver.a().whileTrue(drivetrain.applyRequest(() -> brake).withName("Brake"));

        // Robot-centric creep. Positive Y is robot-left.
        controllerDriver.dpadUp().whileTrue(teleopDriveStyle.nudgeCommand(1, 0));
        controllerDriver.dpadDown().whileTrue(teleopDriveStyle.nudgeCommand(-1, 0));
        controllerDriver.dpadLeft().whileTrue(teleopDriveStyle.nudgeCommand(0, 1));
        controllerDriver.dpadRight().whileTrue(teleopDriveStyle.nudgeCommand(0, -1));

        // Reseed field-centric heading
        controllerDriver.y().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        controllerDriver.x().whileTrue(driveToPose.toNearestForCurrentAlliance());
    }

    private void configureOperatorBindings() {
        // TODO: add operator buttons here once the mechanisms exist (use controllerOperator)
    }

    private void configureLEDBindings() {
        Trigger isEndgame = new Trigger(() ->
                RobotState.isTeleopEnabled()
                        && MatchState.getMatchTime() > 0
                        && MatchState.getMatchTime() <= ENDGAME_ALERT_SECONDS);

        isEndgame.whileTrue(leds.requestStateCommand(LEDSubsystem.LEDState.ENDGAME_ALERT));
    }

    /** Idle while disabled so the configured neutral mode is applied to the drive motors. */
    private void configureDisabledIdle() {
        RobotModeTriggers.disabled().whileTrue(
                drivetrain.applyRequest(() -> idle).ignoringDisable(true).withName("DisabledIdle"));
    }

    private void configureTuningBindings() {
        // SysId data is read from the CTRE log, so make sure it is recording
        SignalLogger.start();

        // Choose which SysId routine to run from the dashboard
        sysIdChooser.addDefault("Translation (drive)", CommandSwerveDrivetrain.SysIdMode.TRANSLATION);
        sysIdChooser.add("Steer", CommandSwerveDrivetrain.SysIdMode.STEER);
        sysIdChooser.add("Rotation", CommandSwerveDrivetrain.SysIdMode.ROTATION);
        Tunables.publish("SysId Routine", sysIdChooser);

        // SysId runs only in Utility mode (the old "Test" mode), so it can't fire in Teleop/Auto
        // even if TUNING is left on.
        // View = dynamic, Menu = quasistatic. Right trigger = forward, left trigger = reverse.
        // Each routine should be run exactly once per log.
        Trigger utilityMode = RobotModeTriggers.utility();
        utilityMode.and(controllerDriver.view()).and(controllerDriver.rightTrigger())
                .whileTrue(sysId(true, Direction.FORWARD));
        utilityMode.and(controllerDriver.view()).and(controllerDriver.leftTrigger())
                .whileTrue(sysId(true, Direction.REVERSE));
        utilityMode.and(controllerDriver.menu()).and(controllerDriver.rightTrigger())
                .whileTrue(sysId(false, Direction.FORWARD));
        utilityMode.and(controllerDriver.menu()).and(controllerDriver.leftTrigger())
                .whileTrue(sysId(false, Direction.REVERSE));
    }

    /** Deferred so the chooser is read when the button is pressed, not when the binding is created. */
    private Command sysId(boolean dynamic, Direction direction) {
        return Commands.defer(() -> {
            drivetrain.setSysIdMode(sysIdChooser.getSelected());
            return dynamic ? drivetrain.sysIdDynamic(direction) : drivetrain.sysIdQuasistatic(direction);
        }, Set.of(drivetrain));
    }

    // =====================================================================
    // AUTONOMOUS
    // =====================================================================
    private void registerNamedCommands() {
        // TODO: register the commands that PathPlanner autos refer to by name, for example:
        // NamedCommands.registerCommand("intakeDeploy", intake.deployCommand());
    }

    /** Called by Robot.autonomousInit(). Returns whichever auto is picked on the dashboard. */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    // =====================================================================
    // CALLED BY Robot.java EVERY LOOP
    // =====================================================================
    /** Called from robotPeriodic(), including at competition. */
    public void updateLogging() {
        healthTelemetry.publish();
        moduleTelemetry.publish();
        gyroTelemetry.publish();
    }

    /**
     * Called from robotPeriodic(). Does nothing unless Robot.TUNING is true.
     * Applies changed tunables and publishes plot data under "Tune/Out/".
     */
    public void updateTuning() {
        if (!Robot.TUNING) {
            return;
        }
        teleopDriveStyle.applyChangedTunables();
        tuningTelemetry.publish(teleopDriveStyle.operatorHeading());
    }

    /**
     * Called from disabledPeriodic().
     * Motor configuration is only written while disabled, so it never interrupts driving.
     */
    public void updateWhileDisabled() {
        currentLimits.applyPendingChanges();
    }

    // =====================================================================
    // SIMULATION - only runs in the simulator
    // =====================================================================
    private void setupSimulation() {
        drivetrain.resetPose(new Pose2d(2.0, 4.0, Rotation2d.ZERO)); // PLACEHOLDER: a spot facing tags

        // Temporary: nudges the drivetrain estimate 1 m away from the truth, to watch vision correct it
        controllerDriver.rightStick().onTrue(Commands.runOnce(() ->
                drivetrain.resetPose(drivetrain.getState().Pose.plus(new Transform2d(1.0, 0.0, Rotation2d.ZERO)))));
    }


    /* Button press diagnosis: prints to console when a button is pressed, even while disabled. */
    
    private void configureButtonPrinter() {
        printButtons("Driver", controllerDriver);
        printButtons("Operator", controllerOperator);
    }


    private void printButtons(String name, CommandXboxController c) {
        printOnPress(name, "A", c.a());
        printOnPress(name, "B", c.b());
        printOnPress(name, "X", c.x());
        printOnPress(name, "Y", c.y());
        printOnPress(name, "LeftBumper", c.leftBumper());
        printOnPress(name, "RightBumper", c.rightBumper());
        printOnPress(name, "View", c.view());
        printOnPress(name, "Menu", c.menu());
        printOnPress(name, "LeftStick (click)", c.leftStick());
        printOnPress(name, "RightStick (click)", c.rightStick());
        printOnPress(name, "LeftTrigger", c.leftTrigger());
        printOnPress(name, "RightTrigger", c.rightTrigger());
        printOnPress(name, "DPad Up", c.dpadUp());
        printOnPress(name, "DPad Down", c.dpadDown());
        printOnPress(name, "DPad Left", c.dpadLeft());
        printOnPress(name, "DPad Right", c.dpadRight());
    }

    private static void printOnPress(String controller, String button, Trigger trigger) {
        trigger.onTrue(
            Commands.runOnce(() -> System.out.println(controller + " pressed: " + button))
                .ignoringDisable(true));   // also prints while the robot is disabled
    }
    
}