package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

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
}
