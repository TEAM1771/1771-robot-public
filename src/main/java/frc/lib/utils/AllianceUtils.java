package frc.lib.utils;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Rotation2d;

/** Alliance lookups that default to blue when the Driver Station has not reported one yet. */
public final class AllianceUtils {
    private AllianceUtils() {}

    /** Returns the alliance reported by the Driver Station, if any. */
    public static Optional<Alliance> getAlliance() {
        return MatchState.getAlliance();
    }

    /** Returns true only when the Driver Station reports red. */
    public static boolean isRedAlliance() {
        return getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    /** Returns true when the Driver Station reports blue or has not reported an alliance. */
    public static boolean isBlueAlliance() {
        return getAlliance().orElse(Alliance.BLUE) == Alliance.BLUE;
    }

    /**
     * Returns the direction the drivers face, relative to the field. The field's +X axis points
     * toward the blue alliance wall, so red drivers face 0 degrees and blue drivers face 180
     * degrees.
     */
    public static Rotation2d getForwardDirection() {
        return isRedAlliance() ? Rotation2d.ZERO : Rotation2d.k180deg;
    }
}
