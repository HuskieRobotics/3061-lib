package first.lib.swerve_drivetrain;

import static first.lib.swerve_drivetrain.SwerveDrivetrainConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.swerve_drivetrain.OdometrySampleFilter.Sample;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

class OdometrySampleFilterTest {
  private static final double EPSILON = 1e-9;

  // a square robot whose modules are 0.3 m forward or back and 0.3 m left or right of its center,
  // in the order front left, front right, back left, back right
  private static final Translation2d[] MODULE_LOCATIONS = {
    new Translation2d(0.3, 0.3),
    new Translation2d(0.3, -0.3),
    new Translation2d(-0.3, 0.3),
    new Translation2d(-0.3, -0.3)
  };
  private static final double MAX_VELOCITY_MPS = 4.0;
  private static final double MAX_ANGULAR_VELOCITY_RAD_PER_SEC =
      MAX_VELOCITY_MPS / MODULE_LOCATIONS[0].getNorm();

  // the odometry samples are captured at 250 Hz
  private static final double SAMPLE_PERIOD_SECS = 0.004;

  /** Returns a filter for the test robot that uses the same tolerances as the robot code. */
  private static OdometrySampleFilter createFilter() {
    return new OdometrySampleFilter(
        MODULE_LOCATIONS,
        MAX_VELOCITY_MPS,
        MAX_ANGULAR_VELOCITY_RAD_PER_SEC,
        ODOMETRY_MAX_DELTA_SCALAR,
        ODOMETRY_MIN_WHEEL_DELTA_METERS,
        ODOMETRY_MIN_YAW_DELTA_DEG,
        SKID_RATIO_MIN_TRANSLATION_MPS);
  }

  @Test
  void theFirstSampleIsAcceptedAsIs() {
    OdometrySampleFilter filter = createFilter();
    assertFalse(filter.hasAcceptedSample());

    // there's nothing to compare the first sample with, so even a wild one is accepted
    assertTrue(filter.add(sample(0.0, 720.0, 1.0, 2.0, 3.0, 4.0), false));

    assertTrue(filter.hasAcceptedSample());
    assertIntegratedDistances(filter, 1.0, 2.0, 3.0, 4.0);
  }

  @Test
  void aWheelThatMovesFartherThanTheRobotCouldIsRejected() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), false);

    // in 20 ms, a wheel can't move more than three times as far as the robot's top speed allows
    double maxWheelDelta = MAX_VELOCITY_MPS * ODOMETRY_MAX_DELTA_SCALAR * 0.02;
    assertTrue(filter.add(sample(0.02, 0.0, maxWheelDelta, 0.0, 0.0, 0.0), false));
    assertFalse(filter.add(sample(0.04, 0.0, 3.0 * maxWheelDelta, 0.0, 0.0, 0.0), false));

    assertEquals(1, filter.getRejectedSampleCount());
  }

  @Test
  void aCanBusDropoutThatZeroesEverySignalIsRejected() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 90.0, 10.0, 10.0, 10.0, 10.0), false);

    // when a CAN bus drops out, every wheel distance and the gyro's yaw read zero
    assertFalse(filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 0.0, 0.0, 0.0, 0.0), false));

    assertIntegratedDistances(filter, 10.0, 10.0, 10.0, 10.0);
  }

  @Test
  void noDistanceIsLostWhenASampleIsRejected() {
    OdometrySampleFilter filter = createFilter();

    // driving forward at 2 m/s, with a corrupt sample in the middle
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), false);
    filter.add(sample(0.004, 0.0, 0.008, 0.008, 0.008, 0.008), false);
    assertFalse(filter.add(sample(0.008, 0.0, 5.0, 5.0, 5.0, 5.0), false));
    filter.add(sample(0.012, 0.0, 0.024, 0.024, 0.024, 0.024), false);

    // the last sample's displacement spans the rejected one
    assertIntegratedDistances(filter, 0.024, 0.024, 0.024, 0.024);
  }

  @Test
  void aGyroDropoutIsRejectedAtAnyHeading() {
    OdometrySampleFilter filter = createFilter();

    // after two turns, the gyro drops off the bus and reports a yaw of zero; the wrapped difference
    // between the headings is tiny, which is why the continuous yaw is used (this happened in the
    // log that motivated rejecting samples)
    assertEquals(0.21, Rotation2d.fromDegrees(720.21).minus(Rotation2d.ZERO).getDegrees(), 1e-6);

    filter.add(sample(0.0, 720.21, 1.0, 1.0, 1.0, 1.0), false);
    assertFalse(filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 1.0, 1.0, 1.0, 1.0), false));
  }

  @Test
  void withoutTheContinuousYawTheWrappedHeadingIsUsed() {
    OdometrySampleFilter filter = createFilter();

    // logs recorded before the continuous yaw was added don't include it
    filter.add(sampleWithoutContinuousYaw(0.0, 0.0), false);
    assertTrue(filter.add(sampleWithoutContinuousYaw(SAMPLE_PERIOD_SECS, 5.0), false));
    assertFalse(filter.add(sampleWithoutContinuousYaw(2 * SAMPLE_PERIOD_SECS, 95.0), false));

    // a jump of a whole turn can't be detected this way
    assertTrue(filter.add(sampleWithoutContinuousYaw(3 * SAMPLE_PERIOD_SECS, 365.0), false));
  }

  @Test
  void aStalledTimestampFallsBackToTheMinimumTolerances() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(1.0, 0.0, 0.0, 0.0, 0.0, 0.0), false);

    // no time has passed, so only the minimum tolerances allow any motion
    double wheelDelta = ODOMETRY_MIN_WHEEL_DELTA_METERS * 0.9;
    double yawDelta = ODOMETRY_MIN_YAW_DELTA_DEG * 0.9;
    assertTrue(filter.add(sample(1.0, yawDelta, wheelDelta, 0.0, 0.0, 0.0), false));
    assertFalse(filter.add(sample(1.0, yawDelta, 3 * wheelDelta, 0.0, 0.0, 0.0), false));

    // a timestamp that goes backwards is treated the same way, and later samples are still
    // accepted
    assertTrue(filter.add(sample(0.9, yawDelta, 1.5 * wheelDelta, 0.0, 0.0, 0.0), false));
    assertTrue(filter.add(sample(1.004, yawDelta, 2.0 * wheelDelta, 0.0, 0.0, 0.0), false));
  }

  @Test
  void theGyrosAngularVelocityIsMeasuredFromTheLastAcceptedSample() {
    OdometrySampleFilter filter = createFilter();
    Sample newest = sample(0.1, 18.0, 0.0, 0.0, 0.0, 0.0);

    // there's nothing to measure from until a sample has been accepted
    assertEquals(0.0, filter.getGyroAngularVelocity(newest), EPSILON);

    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), false);
    assertEquals(Math.toRadians(18.0) / 0.1, filter.getGyroAngularVelocity(newest), EPSILON);

    // or if no time has passed
    assertEquals(0.0, filter.getGyroAngularVelocity(sample(0.0, 18.0, 0, 0, 0, 0)), EPSILON);
  }

  @Test
  void aRobotDrivingStraightIsNotSkidding() {
    OdometrySampleFilter filter = createFilter();
    SwerveModuleVelocity[] velocities = moduleVelocities(new Translation2d(2.0, 1.0), 0.0);

    assertEquals(1.0, filter.getSkidRatio(velocities, 0.0), EPSILON);
  }

  @Test
  void aRobotDrivingAndTurningIsNotSkidding() {
    OdometrySampleFilter filter = createFilter();

    // turning makes the modules move at different speeds, but the gyro's rotation accounts for it
    SwerveModuleVelocity[] velocities = moduleVelocities(new Translation2d(2.0, 0.0), 3.0);

    assertEquals(1.0, filter.getSkidRatio(velocities, 3.0), 1e-6);
  }

  @Test
  void aRobotPinnedAgainstTheHubIsSkidding() {
    OdometrySampleFilter filter = createFilter();

    // the right modules spin at 3 m/s while the left modules and the gyro are nearly still
    SwerveModuleVelocity[] velocities = {
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO),
      new SwerveModuleVelocity(3.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.05, Rotation2d.ZERO),
      new SwerveModuleVelocity(3.0, Rotation2d.ZERO)
    };

    assertTrue(filter.getSkidRatio(velocities, 0.0) >= SKID_RATIO_THRESHOLD);
  }

  @Test
  void aRobotBarelyMovingIsNotSkidding() {
    OdometrySampleFilter filter = createFilter();

    // near a standstill, sensor noise alone would make the ratio large
    double slow = SKID_RATIO_MIN_TRANSLATION_MPS * 0.9;
    SwerveModuleVelocity[] velocities = {
      new SwerveModuleVelocity(slow, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(slow, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.0, Rotation2d.ZERO)
    };

    assertEquals(1.0, filter.getSkidRatio(velocities, 0.0), EPSILON);
  }

  @Test
  void removingSkidLeavesMotionWithoutSlipUnchanged() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), true);

    filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 0.01, 0.01, 0.01, 0.01), true);

    assertIntegratedDistances(filter, 0.01, 0.01, 0.01, 0.01);
    assertEquals(1, filter.getSkidCorrectedSampleCount());
  }

  @Test
  void removingSkidDiscardsTheDistanceThatASlippingWheelRolled() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), true);

    // the front right wheel slips, rolling three times as far as the robot moved
    filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 0.01, 0.03, 0.01, 0.01), true);

    assertIntegratedDistances(filter, 0.01, 0.01, 0.01, 0.01);
  }

  @Test
  void removingSkidRecoversTheRobotsMotionWhenThreeWheelsSlip() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), true);

    // only the back left wheel grips
    filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 0.03, 0.025, 0.01, 0.02), true);

    assertIntegratedDistances(filter, 0.01, 0.01, 0.01, 0.01);
  }

  @Test
  void withoutSkidTheSlipIsIntegrated() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), false);

    filter.add(sample(SAMPLE_PERIOD_SECS, 0.0, 0.01, 0.03, 0.01, 0.01), false);

    assertIntegratedDistances(filter, 0.01, 0.03, 0.01, 0.01);
    assertEquals(0, filter.getSkidCorrectedSampleCount());
  }

  @Test
  void removingSkidWhileTurningKeepsEachModulesRotation() {
    OdometrySampleFilter filter = createFilter();
    filter.add(sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), true);

    // the robot moves 1 cm forward while turning 0.01 radians, and the front left wheel slips an
    // extra 2 cm in the direction it's pointing
    Translation2d translation = new Translation2d(0.01, 0.0);
    double dtheta = 0.01;
    Translation2d[] trueDisplacements = new Translation2d[MODULE_LOCATIONS.length];
    SwerveModulePosition[] measured = new SwerveModulePosition[MODULE_LOCATIONS.length];
    for (int i = 0; i < MODULE_LOCATIONS.length; i++) {
      trueDisplacements[i] = translation.plus(rotationalComponent(MODULE_LOCATIONS[i], dtheta));
      double slip = (i == 0) ? 0.02 : 0.0;
      measured[i] =
          new SwerveModulePosition(
              trueDisplacements[i].getNorm() + slip, trueDisplacements[i].getAngle().orElseThrow());
    }
    filter.add(
        new Sample(
            SAMPLE_PERIOD_SECS, Rotation2d.fromRadians(dtheta), Math.toDegrees(dtheta), measured),
        true);

    SwerveModulePosition[] integrated = filter.getIntegratedModulePositions();
    for (int i = 0; i < MODULE_LOCATIONS.length; i++) {
      assertEquals(trueDisplacements[i].getNorm(), integrated[i].distance, EPSILON);
      assertEquals(
          trueDisplacements[i].getAngle().orElseThrow().getRadians(),
          integrated[i].angle.getRadians(),
          EPSILON);
    }
  }

  /**
   * Returns a sample in which every wheel points forward.
   *
   * @param timestampSecs the time at which the sample was captured
   * @param yawDeg the gyro's continuous yaw, in degrees
   * @param wheelDistances the distance that each wheel has rolled, in meters
   */
  private static Sample sample(double timestampSecs, double yawDeg, double... wheelDistances) {
    SwerveModulePosition[] positions = new SwerveModulePosition[wheelDistances.length];
    for (int i = 0; i < wheelDistances.length; i++) {
      positions[i] = new SwerveModulePosition(wheelDistances[i], Rotation2d.ZERO);
    }
    return new Sample(timestampSecs, Rotation2d.fromDegrees(yawDeg), yawDeg, positions);
  }

  /** Returns a sample, as recorded in older logs, that doesn't include the continuous yaw. */
  private static Sample sampleWithoutContinuousYaw(double timestampSecs, double yawDeg) {
    Sample sample = sample(timestampSecs, yawDeg, 0.0, 0.0, 0.0, 0.0);
    return new Sample(sample.timestampSecs(), sample.yaw(), Double.NaN, sample.modulePositions());
  }

  /** Returns each module's velocity while the robot translates and rotates. */
  private static SwerveModuleVelocity[] moduleVelocities(
      Translation2d robotVelocity, double omegaRadPerSec) {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[MODULE_LOCATIONS.length];
    for (int i = 0; i < MODULE_LOCATIONS.length; i++) {
      Translation2d velocity =
          robotVelocity.plus(rotationalComponent(MODULE_LOCATIONS[i], omegaRadPerSec));
      velocities[i] =
          new SwerveModuleVelocity(velocity.getNorm(), velocity.getAngle().orElseThrow());
    }
    return velocities;
  }

  /** Returns the motion of a module due to the robot rotating about its center. */
  private static Translation2d rotationalComponent(Translation2d moduleLocation, double rotation) {
    return new Translation2d(-rotation * moduleLocation.getY(), rotation * moduleLocation.getX());
  }

  private static void assertIntegratedDistances(
      OdometrySampleFilter filter, double... expectedDistances) {
    SwerveModulePosition[] integrated = filter.getIntegratedModulePositions();
    for (int i = 0; i < expectedDistances.length; i++) {
      assertEquals(expectedDistances[i], integrated[i].distance, EPSILON, "module " + i);
    }
  }
}
