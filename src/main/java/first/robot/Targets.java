package first.robot;

import java.util.List;
import java.util.Optional;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

import first.robot.subsystems.VisionSubsystem;

/** Game-specific scoring locations. Rewrite the two lists below when a new game is announced. */
public class Targets {

    /**
     * One place the robot can score, described relative to an AprilTag.
     * To add a second spot on the same tag, add another entry with the same tagId.
     * standoffMeters: distance from the tag face to the robot center.
     * lateralMeters: sideways shift from the tag center (verify the sign in sim).
     */
    public record ScoringSpot(String name, int tagId, double standoffMeters, double lateralMeters) {}

    // PLACEHOLDERS: replace with real tag IDs and offsets from the game manual and robot CAD
    public static final List<ScoringSpot> BLUE_SPOTS = List.of(
            new ScoringSpot("Blue 1", 23, 0.8, 0.0),
            new ScoringSpot("Blue 2", 25, 0.8, 0.0),
            new ScoringSpot("Blue 3", 29, 0.8, 0.0));

    public static final List<ScoringSpot> RED_SPOTS = List.of(
            new ScoringSpot("Red 1", 7, 0.8, 0.0),
            new ScoringSpot("Red 2", 9, 0.8, 0.0),
            new ScoringSpot("Red 3", 14, 0.8, 0.0));

    public static List<ScoringSpot> spotsForAlliance(boolean isRedAlliance) {
        return isRedAlliance ? RED_SPOTS : BLUE_SPOTS;
    }

    /** Empty if the tag ID isn't in the field layout, so callers must handle that case. */
    public static Optional<Pose2d> spotPose(ScoringSpot spot) {
        Transform2d robotOffsetFromTag = new Transform2d(
                new Translation2d(spot.standoffMeters(), spot.lateralMeters()),
                // Why 180: the tag's forward axis points away from its face,
                // so the robot must rotate half a turn to look back at it
                Rotation2d.fromDegrees(180));

        return VisionSubsystem.tagLayout()
                .getTagPose(spot.tagId())
                .map(tagPose -> tagPose.toPose2d().transformBy(robotOffsetFromTag));
    }

    /**
     * Call once at startup. Because spots are now plain data, a typo in a tag ID
     * would otherwise only show up as a command that silently does nothing.
     */
    public static void validateSpots() {
        validateSpotList(BLUE_SPOTS);
        validateSpotList(RED_SPOTS);
    }

    private static void validateSpotList(List<ScoringSpot> spots) {
        for (ScoringSpot spot : spots) {
            if (spotPose(spot).isEmpty()) {
                DriverStationErrors.reportError(
                        "Scoring spot '" + spot.name() + "' uses tag " + spot.tagId()
                                + ", which is not in the field layout",
                        false);
            }
        }
    }
}