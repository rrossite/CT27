package first.robot.drive;

import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.Set;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import first.robot.Targets;
import first.robot.Targets.ScoringSpot;
import first.robot.subsystems.CommandSwerveDrivetrain;

/** Game-independent commands that drive the robot to a pose. Spots come from Targets. */
public class DriveToPoseCommands {

    // Coarse approach (PathPlanner)
    private static final PathConstraints PATHFIND_CONSTRAINTS = new PathConstraints(
            3.5,                      // max velocity (m/s)
            3.0,                // max acceleration (m/s^2)
            Units.degreesToRadians(540),     // max angular velocity (rad/s)
            Units.degreesToRadians(720));    // max angular acceleration (rad/s^2)

    private static final double STAGING_DISTANCE_METERS = 0.7;
    private static final double STAGING_END_VELOCITY_METERS_PER_SECOND = 1.0;

    // Fine alignment
    private static final double ALIGN_MAX_SPEED_METERS_PER_SECOND = 2.5;
    private static final double ALIGN_MAX_ACCELERATION_METERS_PER_SECOND_SQUARED = 3.0;
    private static final double ALIGN_POSITION_GAIN = 4.0;
    private static final double POSITION_TOLERANCE_METERS = 0.03;
    private static final double HEADING_TOLERANCE_DEGREES = 2.0;
    private static final double ALIGN_TIMEOUT_SECONDS = 1.5;
    // TODO: team to confirm both values below on the real robot
    private static final double ALIGN_MAX_ROTATION_DEGREES_PER_SECOND = 540; // same as pathfinding
    private static final double ARRIVAL_SPEED_TOLERANCE_METERS_PER_SECOND = 0.1;

    private final CommandSwerveDrivetrain drivetrain;
    private final SwerveRequest.FieldCentricFacingAngle headingDriveRequest;

    public DriveToPoseCommands(
            CommandSwerveDrivetrain drivetrain,
            SwerveRequest.FieldCentricFacingAngle headingDriveRequest) {
        this.drivetrain = drivetrain;
        this.headingDriveRequest = headingDriveRequest;
    }

    // =====================================================================
    // PUBLIC COMMANDS
    // =====================================================================
    public Command toSpot(ScoringSpot spot) {
        // Deferred so the pose is looked up when the button is pressed, not at robot startup
        return Commands.defer(() -> {
            Optional<Pose2d> goalPose = Targets.spotPose(spot);
            if (goalPose.isEmpty()) {
                return Commands.none();
            }
            return approachAndAlign(goalPose.get());
        }, Set.of(drivetrain)).withName("DriveToSpot");
    }

    public Command toNearest(List<ScoringSpot> spots) {
        return Commands.defer(() -> {
            Optional<Pose2d> goalPose = findNearestSpotPose(spots);
            if (goalPose.isEmpty()) {
                return Commands.none();
            }
            return approachAndAlign(goalPose.get());
        }, Set.of(drivetrain)).withName("DriveToSpot");
    }

    public Command toNearestForCurrentAlliance() {
        // Deferred so the alliance and robot position are read when the button is pressed
        return Commands.defer(() -> {
            Optional<Alliance> alliance = MatchState.getAlliance();
            if (alliance.isEmpty()) {
                DriverStationErrors.reportWarning("Drive to spot ignored: alliance unknown", false);
                return Commands.none();
            }

            boolean isRedAlliance = alliance.get() == Alliance.RED;
            Optional<Pose2d> goalPose = findNearestSpotPose(Targets.spotsForAlliance(isRedAlliance));
            if (goalPose.isEmpty()) {
                return Commands.none();
            }

            return approachAndAlign(goalPose.get());
        }, Set.of(drivetrain)).withName("DriveToSpot");
    }

    // =====================================================================
    // APPROACH + ALIGN
    // =====================================================================
    private Command approachAndAlign(Pose2d goalPose) {
        // Compare with the drivetrain pose in the log to see how close we actually got
        Telemetry.log("DriveToPose/GoalPose", goalPose);

        Command coarseApproach = AutoBuilder.pathfindToPose(
                stagingPoseFor(goalPose),
                PATHFIND_CONSTRAINTS,
                STAGING_END_VELOCITY_METERS_PER_SECOND);

        Command fineAlign = alignToPose(goalPose)
                .until(() -> isAtPose(goalPose))
                .withTimeout(ALIGN_TIMEOUT_SECONDS); // safety net so a stuck robot can't hold the button forever

        return coarseApproach.andThen(fineAlign);
    }

    private Pose2d stagingPoseFor(Pose2d finalPose) {
        // Back up along the pose's own forward axis so the last stretch is a straight push at the spot
        Transform2d backUp = new Transform2d(-STAGING_DISTANCE_METERS, 0.0, Rotation2d.ZERO);
        return finalPose.transformBy(backUp);
    }

    private Command alignToPose(Pose2d goalPose) {
        TrapezoidProfile.Constraints profileLimits = new TrapezoidProfile.Constraints(
                ALIGN_MAX_SPEED_METERS_PER_SECOND,
                ALIGN_MAX_ACCELERATION_METERS_PER_SECOND_SQUARED);

        // Created per command so every run starts with clean profile state
        ProfiledPIDController xController =
                new ProfiledPIDController(ALIGN_POSITION_GAIN, 0.0, 0.0, profileLimits);
        ProfiledPIDController yController =
                new ProfiledPIDController(ALIGN_POSITION_GAIN, 0.0, 0.0, profileLimits);

        Command driveRequest = drivetrain.applyRequest(() -> {
            Pose2d currentPose = drivetrain.getState().Pose;

            double fieldVelocityX = xController.calculate(currentPose.getX(), goalPose.getX());
            double fieldVelocityY = yController.calculate(currentPose.getY(), goalPose.getY());

            Translation2d operatorVelocity = toOperatorFrame(new Translation2d(fieldVelocityX, fieldVelocityY));
            Rotation2d operatorTargetHeading = goalPose.getRotation().minus(drivetrain.getOperatorForwardDirection());

            // The request is shared with teleop heading lock, so set the cap here instead of inheriting it
            return headingDriveRequest
                    .withMaxAbsRotationalRate(Units.degreesToRadians(ALIGN_MAX_ROTATION_DEGREES_PER_SECOND))
                    .withVelocityX(operatorVelocity.getX())
                    .withVelocityY(operatorVelocity.getY())
                    .withTargetDirection(operatorTargetHeading);
        });

        return driveRequest.beforeStarting(() -> resetProfiles(xController, yController));
    }

    private void resetProfiles(ProfiledPIDController xController, ProfiledPIDController yController) {
        // Why: the profile must start from the robot's real position and speed,
        // or it commands a jump on the first loop
        Pose2d currentPose = drivetrain.getState().Pose;
        ChassisVelocities robotVelocity = drivetrain.getState().Velocity;

        // State velocity is robot-relative; the profile works in field coordinates
        Translation2d fieldVelocity = new Translation2d(robotVelocity.vx, robotVelocity.vy)
                .rotateBy(currentPose.getRotation());

        xController.reset(currentPose.getX(), fieldVelocity.getX());
        yController.reset(currentPose.getY(), fieldVelocity.getY());
    }

    // =====================================================================
    // HELPERS
    // =====================================================================
    /** Why: on red the operator frame is rotated 180 degrees from the blue-origin field frame. */
    private Translation2d toOperatorFrame(Translation2d fieldVector) {
        Rotation2d operatorForward = drivetrain.getOperatorForwardDirection();
        return fieldVector.rotateBy(operatorForward.unaryMinus());
    }

    private boolean isAtPose(Pose2d goalPose) {
        Pose2d currentPose = drivetrain.getState().Pose;

        double distanceMeters = currentPose.getTranslation().getDistance(goalPose.getTranslation());
        double headingErrorDegrees = Math.abs(
                currentPose.getRotation().minus(goalPose.getRotation()).getDegrees());

        ChassisVelocities velocity = drivetrain.getState().Velocity;
        double speedMetersPerSecond = Math.hypot(velocity.vx, velocity.vy);

        // The speed check keeps a robot that is only passing through from counting as arrived
        return distanceMeters < POSITION_TOLERANCE_METERS
                && headingErrorDegrees < HEADING_TOLERANCE_DEGREES
                && speedMetersPerSecond < ARRIVAL_SPEED_TOLERANCE_METERS_PER_SECOND;
    }

    private Optional<Pose2d> findNearestSpotPose(List<ScoringSpot> spots) {
        Translation2d robotPosition = drivetrain.getState().Pose.getTranslation();

        return spots.stream()
                .map(Targets::spotPose)
                .flatMap(Optional::stream)
                .min(Comparator.comparingDouble(
                        pose -> pose.getTranslation().getDistance(robotPosition)));
    }
}