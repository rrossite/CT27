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
import org.wpilib.math.util.MathUtil;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;

import first.robot.drive.ControllerHelper;
import first.robot.drive.DrivetrainCurrentLimits;
import first.robot.drive.SwerveTelemetry;
import first.robot.drive.TeleopDriveStyle;
import first.robot.drive.TuningTelemetry;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.CommandSwerveDrivetrain;
import first.robot.subsystems.LEDSubsystem;
import first.robot.subsystems.VisionSubsystem;
import first.robot.drive.DriveToPoseCommands;
import first.robot.drive.GyroTelemetry;
import first.robot.drive.ModuleTelemetry;
import first.robot.util.RobotHealthTelemetry;


public class RobotContainer {
    // =====================================================================
    // EDITABLE CONSTANTS - Change these when tuning robot behavior
    // =====================================================================
    // Tunables live next to the code they tune, all under "Tune/" on the dashboard:
    //   driving feel and heading PID -> TeleopDriveStyle
    //   current limits               -> DrivetrainCurrentLimits

    // =====================================================================
    // HARDWARE & SUBSYSTEMS
    // =====================================================================
    private final CommandXboxController controllerDriver = new CommandXboxController(0);
    private final CommandXboxController controllerOperator = new CommandXboxController(1);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final DrivetrainCurrentLimits currentLimits = new DrivetrainCurrentLimits(drivetrain);
    private final TuningTelemetry tuningTelemetry = new TuningTelemetry(drivetrain, currentLimits);

    private static final double FULL_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); //Theoretical top speed at 12 V. The "Speed Scale" tunable multiplies this. 
    private final TeleopDriveStyle teleopDriveStyle = new TeleopDriveStyle(drivetrain, controllerDriver, tuningTelemetry, FULL_SPEED);
    private final SwerveTelemetry logger = new SwerveTelemetry();
    private final RobotHealthTelemetry healthTelemetry = new RobotHealthTelemetry();
    private final ModuleTelemetry moduleTelemetry = new ModuleTelemetry(drivetrain);
    private final GyroTelemetry gyroTelemetry = new GyroTelemetry(drivetrain);
    private final VisionSubsystem vision = new VisionSubsystem(drivetrain::addVisionMeasurement, 
        () -> drivetrain.getState().Pose,
        () -> drivetrain.getState().Velocity);
    private final LEDSubsystem leds = new LEDSubsystem();

    // =====================================================================
    // SWERVE REQUESTS - Pre-configured drive request templates
    // =====================================================================
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    private final DriveToPoseCommands driveToPose = new DriveToPoseCommands(drivetrain, teleopDriveStyle.getHeadingRequest());

    // =====================================================================
    // DASHBOARD CHOOSERS
    // =====================================================================
    private final Selectable<Command> autoChooser;
    private final Selectable<CommandSwerveDrivetrain.SysIdMode> sysIdChooser = new Selectable<>();

    // =====================================================================
    // CONSTRUCTION & INITIALIZATION
    // =====================================================================
    public RobotContainer() {
        registerNamedCommands();
        Targets.validateSpots(); // a wrong tag ID would otherwise fail silently
        autoChooser = AutoBuilder.buildAutoChooser("None");
        Tunables.publish("Auto Mode", autoChooser);

        configureDriveBindings();
        configureOperatorBindings();
        configureLEDBindings();

        if (Robot.TUNING) {
            configureTuningBindings();
            //configureButtonPrinter(); // Diagnostic: prints to console when a button is pressed, even while disabled
        }
        configureDisabledIdle();

        drivetrain.registerTelemetry(logger::telemeterize);

        // Warm up PathPlanner to avoid Java pauses on first use
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
        
        // Simulation only: start somewhere the cameras can see tags
        if (RobotBase.isSimulation()) {
            setupSimulation();
        }

        currentLimits.applyNow();
    }

    // =====================================================================
    // BINDINGS - Button mappings for driver, operator, and tuning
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

        // Reseed field-centric heading. SysId no longer uses Y, so there's no conflict.
        controllerDriver.y().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        controllerDriver.x().whileTrue(driveToPose.toNearestForCurrentAlliance());
    }

    private void configureOperatorBindings() {  
      
    }

    private void configureLEDBindings() {
         new Trigger(() -> 
            RobotState.isTeleopEnabled()
            && MatchState.getMatchTime() > 0
            && MatchState.getMatchTime() <=15.0
        ).whileTrue(leds.requestStateCommand(LEDSubsystem.LEDState.ENDGAME_ALERT)
        );

    }

    private void configureTuningBindings() {
        // SysId data is read from the CTRE log, so make sure it is recording
        SignalLogger.start();

        // Choose which SysId routine to run from the dashboard
        sysIdChooser.addDefault("Translation (drive)", CommandSwerveDrivetrain.SysIdMode.TRANSLATION);
        sysIdChooser.add("Steer", CommandSwerveDrivetrain.SysIdMode.STEER);
        sysIdChooser.add("Rotation", CommandSwerveDrivetrain.SysIdMode.ROTATION);
        Tunables.publish("SysId Routine", sysIdChooser);

        // SysId runs only in Test mode, so it can't fire in Teleop/Auto even if TUNING is left on.
        // Back = dynamic, Start = quasistatic. Right trigger = forward, left trigger = reverse.
        // Each routine should be run exactly once per log.
        var test = RobotModeTriggers.utility();
        test.and(controllerDriver.view()).and(controllerDriver.rightTrigger())
                .whileTrue(sysId(true, Direction.FORWARD));
        test.and(controllerDriver.view()).and(controllerDriver.leftTrigger())
                .whileTrue(sysId(true, Direction.REVERSE));
        test.and(controllerDriver.menu()).and(controllerDriver.rightTrigger())
                .whileTrue(sysId(false, Direction.FORWARD));
        test.and(controllerDriver.menu()).and(controllerDriver.leftTrigger())
                .whileTrue(sysId(false, Direction.REVERSE));

    }

    // =====================================================================
    // LOGGING
    // =====================================================================
    /** Call every loop from Robot.robotPeriodic(), including at competition. */
    public void updateLogging() {
        healthTelemetry.publish();
        moduleTelemetry.publish();
        gyroTelemetry.publish();
    }

    // =====================================================================
    // TUNING SUPPORT - Dashboard and SysId
    // =====================================================================
    /**
     * Call every loop from Robot.robotPeriodic(). Does nothing unless Robot.TUNING is true.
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
     * Call every loop from Robot.disabledPeriodic().
     * Motor configuration is only written while disabled, so it never interrupts driving.
     */
    public void updateWhileDisabled() {
        currentLimits.applyPendingChanges();

    }

    /** Deferred so the chooser is read when the button is pressed, not when the binding is created. */
    private Command sysId(boolean dynamic, Direction direction) {
        return Commands.defer(() -> {
            drivetrain.setSysIdMode(sysIdChooser.getSelected());
            return dynamic ? drivetrain.sysIdDynamic(direction) : drivetrain.sysIdQuasistatic(direction);
        }, Set.of(drivetrain));
    }

    // =====================================================================
    // AUTONOMOUS - Named commands and auto selection
    // =====================================================================
    /** Intake for autonomous only: stops waiting after a timeout and does not leave the rollers running. */

    
    private void registerNamedCommands() {

    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    // =====================================================================
    // DISABLED BEHAVIOR
    // =====================================================================
    /** Idle while disabled so the configured neutral mode is applied to the drive motors. */
    private void configureDisabledIdle() {
        RobotModeTriggers.disabled().whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true).withName("DisabledIdle"));
    }

    // =====================================================================
    // SIMULATION - Sim-only initialization (at bottom)
    // =====================================================================
    
    
    private void setupSimulation() {
        // Simulation only: start somewhere the cameras can see tags
        drivetrain.resetPose(new Pose2d(2.0, 4.0, Rotation2d.ZERO)); // PLACEHOLDER: a spot facing tags

        // Temporary sim-only binding that nudges the drivetrain estimate away from the truth        
        controllerDriver.rightStick().onTrue(Commands.runOnce(() ->
            drivetrain.resetPose(drivetrain.getState().Pose.plus(new Transform2d(1.0, 0.0, Rotation2d.ZERO)))));
    }

    /* Button press diagnosis: prints to console when a button is pressed, even while disabled. */
    /*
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
    */
}