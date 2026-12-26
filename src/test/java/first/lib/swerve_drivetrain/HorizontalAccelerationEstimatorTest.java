package first.lib.swerve_drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class HorizontalAccelerationEstimatorTest {
  private static final double EPSILON = 1e-9;
  private static final double STANDARD_GRAVITY = 9.80665;

  @Test
  void noAccelerationIsReportedUntilTheRobotHasBeenDisabled() {
    HorizontalAccelerationEstimator estimator = new HorizontalAccelerationEstimator();
    assertEquals(0.0, estimator.update(5.0, 0.0, STANDARD_GRAVITY, true), EPSILON);
    assertEquals(0.0, estimator.getOneG(), EPSILON);
  }

  @Test
  void anAccelerometerThatReportsNothingGivesNoReference() {
    HorizontalAccelerationEstimator estimator = new HorizontalAccelerationEstimator();
    assertEquals(0.0, estimator.update(0.0, 0.0, 0.0, false), EPSILON);
    assertEquals(0.0, estimator.update(0.0, 0.0, 0.0, true), EPSILON);
    assertEquals(0.0, estimator.getOneG(), EPSILON);
  }

  @Test
  void accelerationIsInGWhateverTheAccelerometersUnits() {
    // the same 1.5 g push, in m/s² and in g
    HorizontalAccelerationEstimator metersPerSecondSquared = new HorizontalAccelerationEstimator();
    metersPerSecondSquared.update(0.0, 0.0, STANDARD_GRAVITY, false);
    assertEquals(STANDARD_GRAVITY, metersPerSecondSquared.getOneG(), EPSILON);
    assertEquals(
        1.5,
        metersPerSecondSquared.update(1.5 * STANDARD_GRAVITY, 0.0, STANDARD_GRAVITY, true),
        EPSILON);

    HorizontalAccelerationEstimator g = new HorizontalAccelerationEstimator();
    g.update(0.0, 0.0, 1.0, false);
    assertEquals(1.0, g.getOneG(), EPSILON);
    assertEquals(1.5, g.update(1.5, 0.0, 1.0, true), EPSILON);
  }

  @Test
  void accelerationIsHorizontalWhateverTheAccelerometersMounting() {
    // mounted on its side and upside down: gravity reads along -y
    HorizontalAccelerationEstimator estimator = new HorizontalAccelerationEstimator();
    estimator.update(0.0, -1.0, 0.0, false);
    // pushed 0.6 g along x and 0.8 g along z, both horizontal for this mounting
    assertEquals(1.0, estimator.update(0.6, -1.0, 0.8, true), EPSILON);
    // a bump straight up isn't horizontal
    assertEquals(0.0, estimator.update(0.0, -2.5, 0.0, true), EPSILON);
  }

  @Test
  void accelerationIsHorizontalWhenTheAccelerometerIsTilted() {
    // tilted 30° about x
    double y = Math.sin(Math.toRadians(30.0));
    double z = Math.cos(Math.toRadians(30.0));
    HorizontalAccelerationEstimator estimator = new HorizontalAccelerationEstimator();
    estimator.update(0.0, y, z, false);
    // 1.2 g along the accelerometer's x axis, which is horizontal
    assertEquals(1.2, estimator.update(1.2, y, z, true), EPSILON);
    // 2 g straight down, which isn't horizontal
    assertEquals(0.0, estimator.update(0.0, 3.0 * y, 3.0 * z, true), EPSILON);
  }

  @Test
  void theReferenceFollowsTheReadingsOnlyWhileTheRobotIsDisabled() {
    HorizontalAccelerationEstimator estimator = new HorizontalAccelerationEstimator();
    estimator.update(0.0, 0.0, 1.0, false);

    // a long, hard push while enabled doesn't move the reference
    for (int i = 0; i < 500; i++) {
      assertEquals(1.0, estimator.update(1.0, 0.0, 1.0, true), EPSILON);
    }
    assertEquals(1.0, estimator.getOneG(), EPSILON);

    // while disabled, the reference follows the readings
    for (int i = 0; i < 500; i++) {
      estimator.update(0.0, 0.0, 2.0, false);
    }
    assertEquals(2.0, estimator.getOneG(), 1e-3);
  }
}
