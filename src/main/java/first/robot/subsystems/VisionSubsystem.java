package first.robot.subsystems;

import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.stream.Collectors;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.Utils;

/**
 * Two PhotonVision cameras (one Raspberry Pi 5) -> filtered pose measurements -> drivetrain.
 * Also contains the PhotonLib camera simulation used by the WPILib sim GUI.
 *
 * Written against the PhotonLib API where PhotonPoseEstimator takes (layout, robotToCamera) and
 * exposes estimateCoprocMultiTagPose / estimateLowestAmbiguityPose. If your installed PhotonLib is
 * older, the constructor and estimate calls will differ; follow the docs for your version.
 * NOTE: you need a PhotonLib build made for WPILib 2027 alpha 7 (older alpha builds won't work).
 */
public class VisionSubsystem extends SubsystemBase {

    @FunctionalInterface
    public interface VisionMeasurementConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    // ---------------------------------------------------------------------------------------
    // Field layout. This MUST match the layout selected in the PhotonVision UI on the Pi.
    // Pick the one your event uses (welded vs AndyMark, if the game has both).
    // ---------------------------------------------------------------------------------------
    private static final Field TAG_LAYOUT = Field.loadField(Fields.DEFAULT_FIELD);

    public static Field tagLayout() {
        return TAG_LAYOUT;
    }

    // ---------------------------------------------------------------------------------------
    // Camera names MUST match the nicknames set in the PhotonVision UI.
    // ---------------------------------------------------------------------------------------
    private static final String LEFT_NAME = "CamLeft";
    private static final String RIGHT_NAME = "CamRight";

    // ---------------------------------------------------------------------------------------
    // Robot -> camera transforms. PLACEHOLDERS - measure from the robot's center on the floor.
    // Translation: x forward, y left, z up (meters).
    // Rotation: roll, pitch, yaw (radians). +pitch tilts the camera DOWN (so tilted up = negative),
    // +yaw is counter-clockwise viewed from above.
    // ---------------------------------------------------------------------------------------
    private static final Transform3d ROBOT_TO_LEFT = new Transform3d(
        new Translation3d(Units.inchesToMeters(10.0), Units.inchesToMeters(10.0), Units.inchesToMeters(20.0)),
        new Rotation3d(0.0, Units.degreesToRadians(-20.0), Units.degreesToRadians(30.0)));

    private static final Transform3d ROBOT_TO_RIGHT = new Transform3d(
        new Translation3d(Units.inchesToMeters(10.0), Units.inchesToMeters(-10.0), Units.inchesToMeters(20.0)),
        new Rotation3d(0.0, Units.degreesToRadians(-20.0), Units.degreesToRadians(-30.0)));

    // Rejection thresholds
    private static final double MAX_SINGLE_TAG_AMBIGUITY = 0.2;
    private static final double MAX_SINGLE_TAG_DIST_METERS = 4.0;
    private static final double MAX_Z_ERROR_METERS = 0.75;   // robot should be on the floor
    private static final double FIELD_MARGIN_METERS = 0.5;

    // Base standard deviations [x m, y m, theta rad], scaled by distance^2 below.
    // Theta is set huge so the gyro owns heading. Lower the multi-tag value if you want vision
    // to correct heading.
    private static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(4.0, 4.0, 999999.0);
    private static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 999999.0);

    // ---------------------------------------------------------------------------------------
    // Simulation settings
    // ---------------------------------------------------------------------------------------
    /**
     * true  = the simulated cameras are placed at the drivetrain's own pose estimate. Easy and
     *         robust, but circular: vision can never "correct" anything because the cameras see
     *         exactly where the estimator thinks the robot is. Good for checking transforms,
     *         tag visibility, and that data flows end to end.
     * false = keep an independent "true" pose integrated from the module-measured chassis speeds.
     *         Now you can offset the drivetrain estimate and watch vision pull it back. Caveat:
     *         if something resets the drivetrain pose (e.g. PathPlanner at auto start), the true
     *         pose does NOT follow, and vision will fight the reset.
     */
    private static final boolean SIM_TRUTH_IS_DRIVETRAIN_POSE = true;
    private static final double SIM_DIAGONAL_FOV_DEG = 79.0; // 
    private static final boolean SIM_DRAW_WIREFRAME = false; // pretty but CPU heavy
    private static final double SIM_DT_SECONDS = 0.020;

    private enum RejectReason { NONE, NO_TAGS, OFF_FLOOR, OFF_FIELD, HIGH_AMBIGUITY, TOO_FAR }

    private static final class Cam {
        final String name;
        final Transform3d robotToCamera;
        final PhotonCamera camera;
        final PhotonPoseEstimator estimator;

        // Telemetry (shown on the dashboard so you can see what each camera is doing)
        int tagsVisible = 0;
        String tagIds = "";
        int accepted = 0;
        int rejected = 0;

        Cam(String name, Transform3d robotToCamera) {
            this.name = name;
            this.robotToCamera = robotToCamera;
            this.camera = new PhotonCamera(name);
            this.estimator = new PhotonPoseEstimator(TAG_LAYOUT, robotToCamera); // one per camera
        }
    }

    private final Cam[] cams = {
        new Cam(LEFT_NAME, ROBOT_TO_LEFT),
        new Cam(RIGHT_NAME, ROBOT_TO_RIGHT)
    };

    private final VisionMeasurementConsumer consumer;
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisVelocities> speedsSupplier;

    // Simulation state (null on a real robot)
    private VisionSystemSim visionSim = null;
    private Pose2d simTruePose = null;

    /**
     * @param consumer       receives accepted vision measurements (drivetrain::addVisionMeasurement)
     * @param poseSupplier   current drivetrain pose estimate (only used in simulation)
     * @param speedsSupplier current robot-relative chassis velocities (only used in simulation)
     */
    public VisionSubsystem(
        VisionMeasurementConsumer consumer,
        Supplier<Pose2d> poseSupplier,
        Supplier<ChassisVelocities> speedsSupplier
    ) {
        this.consumer = consumer;
        this.poseSupplier = poseSupplier;
        this.speedsSupplier = speedsSupplier;

        if (RobotBase.isSimulation()) {
            setupSimulation();
        }
    }

    @Override
    public void periodic() {
        for (Cam cam : cams) {
            processNewResults(cam);
            publishCameraStatus(cam);
        }
    }

    private void processNewResults(Cam cam) {
        // Process EVERY unread result so no frames are dropped
        List<PhotonPipelineResult> results = cam.camera.getAllUnreadResults();
        for (PhotonPipelineResult result : results) {
            estimatePose(cam, result).ifPresent(estimate -> useOrReject(cam, estimate));
        }

        // The dashboard only shows the newest frame, so older frames don't need this text
        if (!results.isEmpty()) {
            updateVisibleTags(cam, results.get(results.size() - 1));
        }
    }

    private Optional<EstimatedRobotPose> estimatePose(Cam cam, PhotonPipelineResult result) {
        Optional<EstimatedRobotPose> estimate = cam.estimator.estimateCoprocMultiTagPose(result);
        if (estimate.isEmpty()) {
            estimate = cam.estimator.estimateLowestAmbiguityPose(result); // single-tag fallback
        }
        return estimate;
    }

    private void useOrReject(Cam cam, EstimatedRobotPose estimate) {
        String key = "Vision/" + cam.name + "/";
        Pose2d pose = estimate.estimatedPose.toPose2d();
        RejectReason rejectReason = findRejectReason(estimate);

        publishEstimate(key, estimate, rejectReason);

        if (rejectReason != RejectReason.NONE) {
            cam.rejected++;
            // Lets us see on the field where the bad estimates were
            Telemetry.log(key + "RejectedPose", pose);
            return;
        }

        cam.accepted++;
        Matrix<N3, N1> stdDevs = getStdDevs(estimate);
        Telemetry.log(key + "AcceptedPose", pose);
        Telemetry.log(key + "StdDevXY (m)", stdDevs.get(0, 0));
        consumer.accept(pose, estimate.timestampSeconds, stdDevs);
    }

    private void publishEstimate(String key, EstimatedRobotPose estimate, RejectReason rejectReason) {
        Telemetry.log(key + "RejectReason", rejectReason.name());
        Telemetry.log(key + "EstimatedPose3d", estimate.estimatedPose);
        Telemetry.log(key + "TagsUsed", estimate.targetsUsed.size());
        Telemetry.log(key + "AvgTagDistance (m)", averageTagDistance(estimate));

        // Should be small and positive. Anything else means the camera and drivetrain clocks differ.
        Telemetry.log(key + "MeasurementAge (s)", Utils.getCurrentTimeSeconds() - estimate.timestampSeconds);
    }

    private void publishCameraStatus(Cam cam) {
        String key = "Vision/" + cam.name + "/";
        Telemetry.log(key + "Connected", cam.camera.isConnected());
        Telemetry.log(key + "TagsVisible", cam.tagsVisible);
        Telemetry.log(key + "TagIds", cam.tagIds);
        Telemetry.log(key + "Accepted", cam.accepted);
        Telemetry.log(key + "Rejected", cam.rejected);
    }

    private void updateVisibleTags(Cam cam, PhotonPipelineResult result) {
        cam.tagsVisible = result.getTargets().size();
        cam.tagIds = result.getTargets().stream()
            .map(t -> String.valueOf(t.getFiducialId()))
            .collect(Collectors.joining(","));
    }

    private RejectReason findRejectReason(EstimatedRobotPose estimate) {
        List<PhotonTrackedTarget> targets = estimate.targetsUsed;
        if (targets.isEmpty()) {
            return RejectReason.NO_TAGS;
        }

        var pose = estimate.estimatedPose;
        if (Math.abs(pose.getZ()) > MAX_Z_ERROR_METERS) {
            return RejectReason.OFF_FLOOR;
        }
        if (pose.getX() < -FIELD_MARGIN_METERS
            || pose.getX() > TAG_LAYOUT.getFieldLength() + FIELD_MARGIN_METERS
            || pose.getY() < -FIELD_MARGIN_METERS
            || pose.getY() > TAG_LAYOUT.getFieldWidth() + FIELD_MARGIN_METERS) {
            return RejectReason.OFF_FIELD;
        }

        if (targets.size() == 1) {
            return findSingleTagRejectReason(targets.get(0));
        }
        return RejectReason.NONE;
    }

    private RejectReason findSingleTagRejectReason(PhotonTrackedTarget target) {
        double ambiguity = target.getPoseAmbiguity();
        // PhotonVision reports a negative value when it could not calculate ambiguity
        if (ambiguity < 0 || ambiguity > MAX_SINGLE_TAG_AMBIGUITY) {
            return RejectReason.HIGH_AMBIGUITY;
        }
        if (target.getBestCameraToTarget().getTranslation().getNorm() > MAX_SINGLE_TAG_DIST_METERS) {
            return RejectReason.TOO_FAR;
        }
        return RejectReason.NONE;
    }

    private double averageTagDistance(EstimatedRobotPose estimate) {
        return estimate.targetsUsed.stream()
            .mapToDouble(target -> target.getBestCameraToTarget().getTranslation().getNorm())
            .average()
            .orElse(Double.MAX_VALUE);
    }

    private Matrix<N3, N1> getStdDevs(EstimatedRobotPose est) {
        double avgDist = averageTagDistance(est);

        Matrix<N3, N1> base = est.targetsUsed.size() > 1 ? MULTI_TAG_STD_DEVS : SINGLE_TAG_STD_DEVS;
        return base.times(1.0 + (avgDist * avgDist) / 30.0); // trust shrinks with distance
    }

    // =======================================================================================
    // Simulation
    // =======================================================================================

    private void setupSimulation() {
        visionSim = new VisionSystemSim("main");
        visionSim.addAprilTags(TAG_LAYOUT);

        // Approximate OV9281 behavior. Replace with your calibration for better realism.
        var props = new SimCameraProperties();
        props.setCalibration(1280, 800, Rotation2d.fromDegrees(SIM_DIAGONAL_FOV_DEG));
        props.setCalibError(0.25, 0.08);
        props.setFPS(30);
        props.setAvgLatencyMs(35);
        props.setLatencyStdDevMs(5);

        for (Cam cam : cams) {
            // Writes simulated results into the same PhotonCamera that periodic() reads
            var camSim = new PhotonCameraSim(cam.camera, props);
            camSim.enableDrawWireframe(SIM_DRAW_WIREFRAME);
            visionSim.addCamera(camSim, cam.robotToCamera);
        }
    }

    /**
     * Pose exponential: moves a pose along a constant-curvature arc described by a robot-relative
     * (dx, dy, dtheta). Same math as the old Pose2d.exp(Twist2d), written out because the 2027
     * API moved/removed that method.
     */
    private static Pose2d integratePose(Pose2d pose, double dx, double dy, double dtheta) {
        double s;
        double c;
        if (Math.abs(dtheta) < 1e-9) {
            s = 1.0 - dtheta * dtheta / 6.0;
            c = 0.5 * dtheta;
        } else {
            s = Math.sin(dtheta) / dtheta;
            c = (1.0 - Math.cos(dtheta)) / dtheta;
        }
        var transform = new Transform2d(
            new Translation2d(dx * s - dy * c, dx * c + dy * s),
            Rotation2d.fromRadians(dtheta));
        return pose.plus(transform);
    }

    private int simTick = 0;
   @Override
    public void simulationPeriodic() {
        Pose2d truth;
        if (SIM_TRUTH_IS_DRIVETRAIN_POSE) {
            truth = poseSupplier.get();
        } else {
            if (simTruePose == null) {
                simTruePose = poseSupplier.get();
            }
            ChassisVelocities s = speedsSupplier.get();
            simTruePose = integratePose(simTruePose,
                s.vx * SIM_DT_SECONDS, s.vy * SIM_DT_SECONDS, s.omega * SIM_DT_SECONDS);
            truth = simTruePose;
        }

        // Cameras only produce 30 FPS, so updating every other 20 ms loop (25 Hz) is plenty
        if (simTick++ % 2 == 0) {
            visionSim.update(truth);
        }

        visionSim.getDebugField().getObject("DrivetrainEstimate").setPose(poseSupplier.get());
        Telemetry.log("Vision Sim Field", visionSim.getDebugField());
    }
}