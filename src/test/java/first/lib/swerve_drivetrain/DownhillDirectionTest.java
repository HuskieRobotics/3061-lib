package first.lib.swerve_drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/** Tests the direction in which SwerveDrivetrain.untilt drives a tilted robot. */
class DownhillDirectionTest {
  private static final double EPSILON_DEG = 1e-6;

  @Test
  void aRobotPitchedNoseDownIsDownhillForward() {
    // a positive pitch rotates the robot's front (its positive x axis) down
    assertEquals(0.0, SwerveDrivetrain.getDownhillDirection(0.0, 10.0).getDegrees(), EPSILON_DEG);
    assertEquals(
        180.0,
        Math.abs(SwerveDrivetrain.getDownhillDirection(0.0, -10.0).getDegrees()),
        EPSILON_DEG);
  }

  @Test
  void aRobotRolledLeftSideUpIsDownhillToItsRight() {
    // a positive roll rotates the robot's left side (its positive y axis) up
    assertEquals(-90.0, SwerveDrivetrain.getDownhillDirection(10.0, 0.0).getDegrees(), EPSILON_DEG);
    assertEquals(90.0, SwerveDrivetrain.getDownhillDirection(-10.0, 0.0).getDegrees(), EPSILON_DEG);
  }

  @Test
  void theDirectionIsGravityProjectedOntoTheRobotsPlane() {
    double[][] rollsAndPitches = {{20.0, 40.0}, {-35.0, 15.0}, {50.0, -60.0}, {-10.0, -25.0}};
    for (double[] rollAndPitch : rollsAndPitches) {
      double rollDeg = rollAndPitch[0];
      double pitchDeg = rollAndPitch[1];
      for (double yawDeg : new double[] {0.0, 70.0}) {
        Rotation3d robotRotation =
            new Rotation3d(
                Math.toRadians(rollDeg), Math.toRadians(pitchDeg), Math.toRadians(yawDeg));
        // gravity in the field's frame, rotated into the robot's frame
        Translation3d gravity = new Translation3d(0.0, 0.0, -1.0).rotateBy(robotRotation.inverse());
        Rotation2d expected = new Rotation2d(gravity.getX(), gravity.getY());

        Rotation2d actual = SwerveDrivetrain.getDownhillDirection(rollDeg, pitchDeg);
        assertEquals(
            0.0,
            expected.minus(actual).getDegrees(),
            EPSILON_DEG,
            "roll " + rollDeg + ", pitch " + pitchDeg + ", yaw " + yawDeg);
      }
    }
  }
}
