package first.lib.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Flips positions, rotations, and poses from one alliance's end of the field to the other's, using
 * the field's symmetry (FieldConstants.fieldSymmetry). The origin of WPILib's field coordinate
 * system is the center of the field (from 2027); so, flipping doesn't depend on the field's size.
 * Flipping twice gives back the original.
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
    return flip(translation, FieldConstants.fieldSymmetry);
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

  /**
   * Configures how PathPlanner and BLine flip auto paths to the red alliance's end of the field, to
   * match this class. Their 2027 releases that support WPILib's 2027 beta still use the field
   * coordinate system from 2026 and earlier, whose origin is the corner of the field: they flip a
   * position by subtracting it from the size of the field. The origin is now the center of the
   * field, where flipping a position is negating it; so, their field size is set to zero.
   *
   * <p>FIXME: remove this, and convert the auto paths with the libraries' tools instead, once
   * PathPlanner and BLine support WPILib's 2027 field coordinate system (refer to
   * https://github.com/HuskieRobotics/3061-lib/issues/188).
   */
  public static void configurePathLibraries() {
    com.pathplanner.lib.util.FlippingUtil.fieldSizeX = 0.0;
    com.pathplanner.lib.util.FlippingUtil.fieldSizeY = 0.0;
    com.pathplanner.lib.util.FlippingUtil.symmetryType =
        switch (FieldConstants.fieldSymmetry) {
          case ROTATIONAL -> com.pathplanner.lib.util.FlippingUtil.FieldSymmetry.kRotational;
          case MIRRORED -> com.pathplanner.lib.util.FlippingUtil.FieldSymmetry.kMirrored;
        };
    bline.field.FlippingUtil.fieldSizeX = 0.0;
    bline.field.FlippingUtil.fieldSizeY = 0.0;
    bline.field.FlippingUtil.symmetryType =
        switch (FieldConstants.fieldSymmetry) {
          case ROTATIONAL -> bline.field.FlippingUtil.FieldSymmetry.kRotational;
          case MIRRORED -> bline.field.FlippingUtil.FieldSymmetry.kMirrored;
        };
  }

  static Translation2d flip(Translation2d translation, Symmetry symmetry) {
    return switch (symmetry) {
      // turned 180° about the center of the field
      case ROTATIONAL -> new Translation2d(-translation.getX(), -translation.getY());
      // reflected across the center line (the y axis)
      case MIRRORED -> new Translation2d(-translation.getX(), translation.getY());
    };
  }

  static Rotation2d flip(Rotation2d rotation, Symmetry symmetry) {
    return switch (symmetry) {
      case ROTATIONAL -> rotation.plus(Rotation2d.PI);
      case MIRRORED -> Rotation2d.PI.minus(rotation);
    };
  }
}
