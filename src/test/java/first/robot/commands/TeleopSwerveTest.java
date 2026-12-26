package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class TeleopSwerveTest {
  private static final double EPSILON = 1e-9;

  // the deadband, below which a stick is treated as centered
  private static final double DEADBAND = 0.1;

  @Test
  void aStickWithinTheDeadbandCommandsNothing() {
    for (double value : new double[] {0.0, 0.05, -0.05, DEADBAND, -DEADBAND}) {
      assertEquals(0.0, TeleopSwerve.modifyAxis(value, 2.0), EPSILON);
    }
  }

  @Test
  void aStickPushedAllTheWayCommandsFullSpeedInItsDirection() {
    assertEquals(1.0, TeleopSwerve.modifyAxis(1.0, 2.0), EPSILON);
    assertEquals(-1.0, TeleopSwerve.modifyAxis(-1.0, 2.0), EPSILON);
  }

  @Test
  void theOutputRisesFromZeroAtTheEdgeOfTheDeadband() {
    // halfway between the deadband and full is half of the range that remains after the deadband;
    // squared, that's a quarter
    double halfway = (1.0 + DEADBAND) / 2.0;
    assertEquals(0.25, TeleopSwerve.modifyAxis(halfway, 2.0), EPSILON);
    assertEquals(-0.25, TeleopSwerve.modifyAxis(-halfway, 2.0), EPSILON);
  }

  @Test
  void pushingTheStickFartherNeverCommandsLess() {
    for (double power : new double[] {1.0, 1.5, 2.0, 3.0}) {
      double previous = TeleopSwerve.modifyAxis(-1.0, power);
      for (double value = -1.0; value <= 1.0; value += 0.01) {
        double modified = TeleopSwerve.modifyAxis(value, power);
        assertTrue(modified >= previous, "power " + power + " at " + value);
        previous = modified;
      }
    }
  }

  @Test
  void aPowerThatIsNotAWholeNumberWorksInBothDirections() {
    // Math.pow of a negative number to the 1.5 power is NaN; the sign must be applied afterwards
    double forward = TeleopSwerve.modifyAxis(0.55, 1.5);
    double backward = TeleopSwerve.modifyAxis(-0.55, 1.5);
    assertEquals(Math.pow(0.5, 1.5), forward, EPSILON);
    assertEquals(-forward, backward, EPSILON);
  }

  @Test
  void aTranslationStickPushedAlongOneAxisIsShapedAsThatAxisAlone() {
    for (double value : new double[] {0.05, 0.3, 0.55, 1.0, -0.7}) {
      Translation2d alongX = TeleopSwerve.modifyTranslation(value, 0.0, 2.0);
      assertEquals(TeleopSwerve.modifyAxis(value, 2.0), alongX.getX(), EPSILON);
      assertEquals(0.0, alongX.getY(), EPSILON);
      Translation2d alongY = TeleopSwerve.modifyTranslation(0.0, value, 2.0);
      assertEquals(TeleopSwerve.modifyAxis(value, 2.0), alongY.getY(), EPSILON);
    }
  }

  @Test
  void aTranslationStickInTheCornerCommandsFullSpeedNotMore() {
    Translation2d corner = TeleopSwerve.modifyTranslation(1.0, 1.0, 2.0);
    assertEquals(1.0, corner.getNorm(), EPSILON);
    assertEquals(45.0, Math.toDegrees(Math.atan2(corner.getY(), corner.getX())), EPSILON);
  }

  @Test
  void theTranslationDeadbandIsRound() {
    // each axis is within the deadband, but the stick is pushed past it diagonally
    double justPast = (DEADBAND + 0.01) / Math.sqrt(2.0);
    assertTrue(TeleopSwerve.modifyTranslation(justPast, justPast, 2.0).getNorm() > 0.0);
    double justWithin = (DEADBAND - 0.01) / Math.sqrt(2.0);
    assertEquals(0.0, TeleopSwerve.modifyTranslation(justWithin, justWithin, 2.0).getNorm(), 0.0);
    assertEquals(0.0, TeleopSwerve.modifyTranslation(0.0, 0.0, 2.0).getNorm(), 0.0);
  }

  @Test
  void theRobotDrivesInTheDirectionTheTranslationStickPoints() {
    for (double[] stick : new double[][] {{0.3, 0.6}, {-0.8, 0.2}, {0.5, -0.5}, {-0.25, -0.9}}) {
      Translation2d modified = TeleopSwerve.modifyTranslation(stick[0], stick[1], 1.5);
      assertEquals(
          Math.toDegrees(Math.atan2(stick[1], stick[0])),
          Math.toDegrees(Math.atan2(modified.getY(), modified.getX())),
          1e-6);
    }
  }
}
