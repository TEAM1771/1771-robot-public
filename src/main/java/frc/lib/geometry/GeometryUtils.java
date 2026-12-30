package frc.lib.geometry;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class GeometryUtils {
    private GeometryUtils() {}

    /**
     * Version of {@link Translation2d#getAngle()} that returns a 0 instead of an empty {@link
     * java.util.Optional}
     *
     * @see Translation2d#getAngle()
     */
    public static Rotation2d getAngle(final Translation2d translation2d) {
        return new Rotation2d(translation2d.getX(), translation2d.getY());
    }
}
