package frc.lib.utils;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Field mirroring and rotation, with the origin at the field center. */
public final class FieldUtils {
    private FieldUtils() {}

    /** Mirrors across the field's long centerline (flips y). */
    public static Translation2d mirrorTopBottom(final Translation2d translation) {
        return new Translation2d(translation.getX(), -translation.getY());
    }

    /** Mirrors across the line between the alliances (flips x). */
    public static Translation2d mirrorCrossField(final Translation2d translation) {
        return new Translation2d(-translation.getX(), translation.getY());
    }

    /** Rotates 180 degrees about the field center, converting between alliance perspectives. */
    public static Translation2d rotateCrossField(final Translation2d translation) {
        return new Translation2d(-translation.getX(), -translation.getY());
    }

    /** Mirrors across the field's long centerline (flips y and heading). */
    public static Pose2d mirrorTopBottom(final Pose2d pose) {
        return new Pose2d(pose.getX(), -pose.getY(), Rotation2d.ZERO.minus(pose.getRotation()));
    }

    /** Mirrors across the line between the alliances (flips x and heading). */
    public static Pose2d mirrorCrossField(final Pose2d pose) {
        return new Pose2d(-pose.getX(), pose.getY(), Rotation2d.k180deg.minus(pose.getRotation()));
    }

    /** Rotates 180 degrees about the field center, converting between alliance perspectives. */
    public static Pose2d rotateCrossField(final Pose2d pose) {
        return new Pose2d(-pose.getX(), -pose.getY(), pose.getRotation().plus(Rotation2d.k180deg));
    }
}
