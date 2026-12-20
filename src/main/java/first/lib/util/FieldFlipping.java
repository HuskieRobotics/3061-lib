package first.lib.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Flips positions, rotations, and poses from one alliance's end of the field to the other's, using
 * the field's symmetry (FieldConstants.fieldSymmetry) and size (FieldConstants.fieldLength and
 * FieldConstants.fieldWidth). Flipping twice gives back the original.
 */
public final class FieldFlipping {
  /** How one alliance's end of the field relates to the other's. */
  public enum Symmetry {
    /** The field looks the same after turning it 180° about its center. */
    ROTATIONAL,
    /** The field looks the same after reflecting it across its center line. */
    MIRRORED
  }

  private FieldFlipping() {}

  /**
   * Flips a position on the field to the other alliance's end.
   *
   * @param translation the position on the field (m)
   * @return the flipped position (m)
   */
  public static Translation2d flip(Translation2d translation) {
    return flip(
        translation,
        FieldConstants.fieldSymmetry,
        FieldConstants.fieldLength,
        FieldConstants.fieldWidth);
  }

  /**
   * Flips a rotation, relative to the field, to the other alliance's end.
   *
   * @param rotation the rotation relative to the field
   * @return the flipped rotation
   */
  public static Rotation2d flip(Rotation2d rotation) {
    return flip(rotation, FieldConstants.fieldSymmetry);
  }

  /**
   * Flips a pose on the field to the other alliance's end.
   *
   * @param pose the pose on the field
   * @return the flipped pose
   */
  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }

  static Translation2d flip(
      Translation2d translation, Symmetry symmetry, double fieldLength, double fieldWidth) {
    return switch (symmetry) {
      case ROTATIONAL ->
          new Translation2d(fieldLength - translation.getX(), fieldWidth - translation.getY());
      case MIRRORED -> new Translation2d(fieldLength - translation.getX(), translation.getY());
    };
  }

  static Rotation2d flip(Rotation2d rotation, Symmetry symmetry) {
    return switch (symmetry) {
      case ROTATIONAL -> rotation.plus(Rotation2d.PI);
      case MIRRORED -> Rotation2d.PI.minus(rotation);
    };
  }
}
