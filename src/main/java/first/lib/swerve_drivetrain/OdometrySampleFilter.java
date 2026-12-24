package first.lib.swerve_drivetrain;

import static first.lib.swerve_drivetrain.SwerveDrivetrainConstants.SUBSYSTEM_NAME;
import static first.robot.Constants.ENABLE_EXTRA_LOGGING;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;

/**
 * Turns the odometry samples queued by the hardware-specific layer into the module positions that
 * are given to the pose estimator. It rejects samples that are physically implausible and, while
 * the wheels are slipping, removes the slip from the samples it accepts.
 *
 * <p>Each sample is compared with the last sample that was accepted, not with the sample before it.
 * So, skipping a sample doesn't lose any distance: the next accepted sample's displacement spans
 * the gap.
 */
final class OdometrySampleFilter {

  /**
   * One odometry sample: the gyro's heading and continuous yaw and each module's position, all
   * captured at the same time.
   *
   * @param timestampSecs the time at which the sample was captured, in seconds
   * @param yaw the gyro's heading, wrapped to [-180, 180] degrees, as given to the pose estimator
   * @param continuousYawDeg the gyro's yaw, which isn't wrapped, in degrees; NaN when replaying a
   *     log that was recorded before the continuous yaw was added to the odometry samples
   * @param modulePositions the distance each module's wheel has rolled and the direction it points
   */
  record Sample(
      double timestampSecs,
      Rotation2d yaw,
      double continuousYawDeg,
      SwerveModulePosition[] modulePositions) {}

  // the location of each module relative to the center of the robot, for calculating the component
  // of each module's motion that is due to the robot rotating; refer to getRotationalComponents
  private final Translation2d[] moduleLocations;
  private final double maxVelocityMPS;
  private final double maxAngularVelocityRadPerSec;
  private final double maxDeltaScalar;
  private final double minWheelDeltaMeters;
  private final double minYawDeltaDeg;
  private final double skidRatioMinTranslationMPS;

  /*
   * The last sample that was accepted. When a CAN bus drops out, Phoenix continues to invoke the
   * telemetry callback with a valid timestamp but with every signal at its default value of zero.
   * Integrating those zeros produces an enormous, bogus twist. Refer to isValid.
   */
  private boolean hasAcceptedSample = false;
  private double lastAcceptedTimestampSecs = 0.0;
  private Rotation2d lastAcceptedYaw = Rotation2d.ZERO;
  // the gyro's continuous yaw at the last accepted sample that included it; refer to
  // getYawChangeDeg
  private double lastAcceptedContinuousYawDeg = 0.0;
  private final SwerveModulePosition[] lastAcceptedModulePositions;

  /*
   * The module positions most recently given to the pose estimator. While the robot is skidding
   * these diverge from the measured positions, so the estimator's baseline has to be tracked
   * separately. Refer to removeSkid.
   */
  private final SwerveModulePosition[] integratedModulePositions;

  private int rejectedSampleCount = 0;
  private int skidCorrectedSampleCount = 0;

  /**
   * Creates a filter for the odometry samples of a swerve drivetrain. The values that the robot
   * uses are in SwerveDrivetrainConstants, which explains how each was chosen.
   *
   * @param moduleLocations the location of each module relative to the center of the robot
   * @param maxVelocityMPS the robot's maximum velocity, in meters per second
   * @param maxAngularVelocityRadPerSec the robot's maximum angular velocity, in radians per second
   * @param maxDeltaScalar how many times farther than the robot's maximum velocities allow a wheel
   *     or the gyro can move between samples before the sample is rejected
   * @param minWheelDeltaMeters the largest change in a wheel's distance between samples that is
   *     always allowed, however little time has passed, in meters; a larger change is allowed only
   *     if the robot could have moved that far in the time that passed (refer to maxDeltaScalar)
   * @param minYawDeltaDeg the largest change in the gyro's yaw between samples that is always
   *     allowed, however little time has passed, in degrees; a larger change is allowed only if the
   *     robot could have turned that far in the time that passed (refer to maxDeltaScalar)
   * @param skidRatioMinTranslationMPS the speed that the fastest module must exceed, after its
   *     rotation is removed, for the skid ratio to be calculated, in meters per second
   */
  OdometrySampleFilter(
      Translation2d[] moduleLocations,
      double maxVelocityMPS,
      double maxAngularVelocityRadPerSec,
      double maxDeltaScalar,
      double minWheelDeltaMeters,
      double minYawDeltaDeg,
      double skidRatioMinTranslationMPS) {
    this.moduleLocations = moduleLocations;
    this.maxVelocityMPS = maxVelocityMPS;
    this.maxAngularVelocityRadPerSec = maxAngularVelocityRadPerSec;
    this.maxDeltaScalar = maxDeltaScalar;
    this.minWheelDeltaMeters = minWheelDeltaMeters;
    this.minYawDeltaDeg = minYawDeltaDeg;
    this.skidRatioMinTranslationMPS = skidRatioMinTranslationMPS;

    this.lastAcceptedModulePositions = new SwerveModulePosition[moduleLocations.length];
    this.integratedModulePositions = new SwerveModulePosition[moduleLocations.length];
    for (int moduleIndex = 0; moduleIndex < moduleLocations.length; moduleIndex++) {
      this.lastAcceptedModulePositions[moduleIndex] = new SwerveModulePosition();
      this.integratedModulePositions[moduleIndex] = new SwerveModulePosition();
    }
  }

  /**
   * Adds the specified sample if it is physically plausible. If it is, the integrated module
   * positions are updated, with the slip removed if the wheels are slipping.
   *
   * @param sample the sample to add
   * @param skidding true if the modules are slipping and their distances should be corrected before
   *     they are integrated; refer to getSkidRatio
   * @return true if the sample was accepted; false if it was rejected
   */
  boolean add(Sample sample, boolean skidding) {
    if (!this.isValid(sample)) {
      // Don't update the last accepted sample. The displacement of each module is computed
      // relative to the last accepted sample, so skipping a sample makes the next accepted sample's
      // displacement span the gap. No distance is lost; it is only deferred.
      this.rejectedSampleCount++;
      return false;
    }

    this.integrate(sample, skidding);
    return true;
  }

  /**
   * Returns true if a sample has been accepted. Until one has, there is nothing to measure a
   * sample's displacement against.
   *
   * @return true if a sample has been accepted
   */
  boolean hasAcceptedSample() {
    return this.hasAcceptedSample;
  }

  /**
   * Returns the module positions to give to the pose estimator. These are the module positions that
   * were measured, except that, while the robot was skidding, the slip was removed. Refer to
   * removeSkid.
   *
   * <p>This returns the filter's own array, which changes as samples are added. The pose estimator
   * copies the positions it is given, so the array can be given to it directly.
   *
   * @return the module positions to give to the pose estimator
   */
  SwerveModulePosition[] getIntegratedModulePositions() {
    return this.integratedModulePositions;
  }

  /**
   * Returns the number of samples that have been rejected, which only increases.
   *
   * @return the number of samples that have been rejected
   */
  int getRejectedSampleCount() {
    return this.rejectedSampleCount;
  }

  /**
   * Returns the number of accepted samples whose slip was removed, which only increases.
   *
   * @return the number of accepted samples whose slip was removed
   */
  int getSkidCorrectedSampleCount() {
    return this.skidCorrectedSampleCount;
  }

  /**
   * Returns the robot's angular velocity, as measured by the gyro, over the interval from the last
   * accepted sample to the specified sample.
   *
   * <p>This is derived from the queued yaw samples rather than from a separate angular velocity
   * signal so that it shares a timebase with the odometry samples it is used to correct.
   *
   * @param newestSample the newest sample, which doesn't have to have been added
   * @return the angular velocity in radians per second, or 0.0 if there is no interval to measure
   */
  double getGyroAngularVelocity(Sample newestSample) {
    if (!this.hasAcceptedSample) {
      return 0.0;
    }

    double elapsedTime = newestSample.timestampSecs() - this.lastAcceptedTimestampSecs;
    if (elapsedTime <= 0.0) {
      return 0.0;
    }

    return UnitConversions.degreesToRadians(this.getYawChangeDeg(newestSample)) / elapsedTime;
  }

  /**
   * Returns the ratio between the translational speed of the fastest module and that of the
   * slowest, after the rotational component of each module's velocity has been removed. A robot
   * that is tracking cleanly has all four modules translating at the same speed, giving a ratio of
   * 1.0; a wheel that is slipping spins faster than the rest and drives the ratio up. Refer to
   * https://www.pramit.gg/post/is-my-robot-skidding for details.
   *
   * <p>The rotational component is derived from the gyro rather than from the modules. A robot
   * pinned against a field element typically breaks traction on one side while the other side
   * grips, and inverse kinematics attributes that left-to-right difference to rotation. Removing
   * that phantom rotation evens out the translational speeds and hides the skid. In a log of the
   * robot being driven into the hub, the right modules spun at 3 m/s while the left modules and the
   * gyro were nearly still, yet the module-derived rotation held the ratio near 2.2.
   *
   * @param moduleVelocities the measured velocity of each module
   * @param omegaRadiansPerSecond the robot's angular velocity as measured by the gyro
   * @return the skid ratio, or 1.0 if the robot is not translating enough to compute one
   */
  double getSkidRatio(SwerveModuleVelocity[] moduleVelocities, double omegaRadiansPerSecond) {
    Translation2d[] rotational = this.getRotationalComponents(omegaRadiansPerSecond);

    double maxTranslation = 0.0;
    double minTranslation = Double.POSITIVE_INFINITY;
    for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
      Translation2d measured =
          new Translation2d(
              moduleVelocities[moduleIndex].velocity, moduleVelocities[moduleIndex].angle);
      double translation = measured.minus(rotational[moduleIndex]).getNorm();
      maxTranslation = Math.max(translation, maxTranslation);
      minTranslation = Math.min(translation, minTranslation);
    }

    if (ENABLE_EXTRA_LOGGING) {
      Logger.recordOutput(SUBSYSTEM_NAME + "/maxTranslation", maxTranslation);
      Logger.recordOutput(SUBSYSTEM_NAME + "/minTranslation", minTranslation);
    }

    // Only calculate the skid ratio if the robot is translating fast enough for it to mean
    // something; near a standstill, sensor noise alone produces ratios in the hundreds. The slowest
    // module's speed is floored rather than required to be nonzero, because a module that is not
    // moving at all while another is moving -- one gripping while the rest spin -- is the strongest
    // indication of skid there is.
    if (maxTranslation > this.skidRatioMinTranslationMPS) {
      return maxTranslation / Math.max(minTranslation, 1e-4);
    }
    return 1.0;
  }

  /**
   * Returns true if the specified sample is physically plausible given the last accepted sample. A
   * sample is rejected if any wheel or the gyro moved farther than the robot could have moved in
   * the elapsed time.
   *
   * @param sample the sample to validate
   * @return true if the sample can be trusted
   */
  private boolean isValid(Sample sample) {
    // Always accept the first sample; there is nothing to compare it against.
    if (!this.hasAcceptedSample) {
      return true;
    }

    // A timestamp that does not advance falls back to the minimum tolerance rather than rejecting
    // the sample outright, so that a stalled timestamp cannot reject every subsequent sample.
    double elapsedTime = Math.max(0.0, sample.timestampSecs() - this.lastAcceptedTimestampSecs);

    double maxWheelDelta =
        Math.max(this.minWheelDeltaMeters, this.maxVelocityMPS * this.maxDeltaScalar * elapsedTime);

    for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
      double wheelDelta =
          Math.abs(
              sample.modulePositions()[moduleIndex].distance
                  - this.lastAcceptedModulePositions[moduleIndex].distance);
      if (wheelDelta > maxWheelDelta) {
        return false;
      }
    }

    double maxYawDelta =
        Math.max(
            this.minYawDeltaDeg,
            UnitConversions.radiansToDegrees(this.maxAngularVelocityRadPerSec)
                * this.maxDeltaScalar
                * elapsedTime);

    // the continuous yaw detects a gyro dropout at any heading; refer to getYawChangeDeg
    double yawDelta = Math.abs(this.getYawChangeDeg(sample));

    return yawDelta <= maxYawDelta;
  }

  /**
   * Returns the change in the gyro's yaw from the last accepted sample to the specified sample.
   *
   * <p>This uses the gyro's continuous yaw rather than its heading. Rotation2d wraps its angle to
   * [-180, 180] degrees, and so does the difference between two of them. A wrapped difference hides
   * a jump of a whole number of turns: a gyro that drops off the bus reports a yaw of zero, and in
   * the log that motivated isValid the robot's yaw was 720.21 degrees, whose wrapped difference
   * from zero is 0.21 degrees and would have been accepted at any threshold. A wrapped difference
   * also aliases any interval in which the robot turned more than half a revolution, such as one
   * that spans a run of rejected samples.
   *
   * <p>Logs recorded before the continuous yaw was added to the odometry samples don't include it.
   * When replaying one of those, this falls back to the wrapped difference between the headings,
   * which still detects a jump unless the robot is near a whole number of turns.
   *
   * @param sample the sample
   * @return the change in the gyro's yaw, in degrees, since the last accepted sample
   */
  private double getYawChangeDeg(Sample sample) {
    if (!Double.isNaN(sample.continuousYawDeg())) {
      return sample.continuousYawDeg() - this.lastAcceptedContinuousYawDeg;
    }
    return sample.yaw().minus(this.lastAcceptedYaw).getDegrees();
  }

  /**
   * Integrates one validated sample into the integrated module positions and makes it the last
   * accepted sample, which subsequent samples are measured against.
   *
   * @param sample the sample to integrate
   * @param skidding true if the modules are slipping and the wheel distances should be corrected
   *     before they are integrated
   */
  private void integrate(Sample sample, boolean skidding) {
    if (!this.hasAcceptedSample) {
      // There is no previous sample to take a displacement against, so seed the integrated
      // positions with the measured ones.
      for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
        this.integratedModulePositions[moduleIndex].distance =
            sample.modulePositions()[moduleIndex].distance;
        this.integratedModulePositions[moduleIndex].angle =
            sample.modulePositions()[moduleIndex].angle;
      }
    } else {
      // The displacement of each module since the last accepted sample, as a vector in the robot
      // frame: how far the wheel rolled, in the direction the wheel was pointing.
      Translation2d[] displacements = new Translation2d[this.moduleLocations.length];
      for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
        displacements[moduleIndex] =
            new Translation2d(
                sample.modulePositions()[moduleIndex].distance
                    - this.lastAcceptedModulePositions[moduleIndex].distance,
                sample.modulePositions()[moduleIndex].angle);
      }

      if (skidding) {
        displacements =
            this.removeSkid(
                displacements, UnitConversions.degreesToRadians(this.getYawChangeDeg(sample)));
        this.skidCorrectedSampleCount++;
      }

      // SwerveDriveKinematics.toTwist2d takes each module's delta as the scalar difference in
      // distance directed along the *end* angle, so storing the magnitude and the direction of the
      // desired displacement makes the estimator integrate exactly that vector. This turns
      // distance into an unsigned path length rather than a signed odometer, which is immaterial
      // because only the difference between consecutive samples is ever read. A module that didn't
      // move has no direction, so it keeps its previous angle.
      for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
        this.integratedModulePositions[moduleIndex].distance +=
            displacements[moduleIndex].getNorm();
        this.integratedModulePositions[moduleIndex].angle =
            displacements[moduleIndex]
                .getAngle()
                .orElse(this.integratedModulePositions[moduleIndex].angle);
      }
    }

    for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
      this.lastAcceptedModulePositions[moduleIndex].distance =
          sample.modulePositions()[moduleIndex].distance;
      this.lastAcceptedModulePositions[moduleIndex].angle =
          sample.modulePositions()[moduleIndex].angle;
    }
    this.hasAcceptedSample = true;
    this.lastAcceptedTimestampSecs = sample.timestampSecs();
    this.lastAcceptedYaw = sample.yaw();
    if (!Double.isNaN(sample.continuousYawDeg())) {
      this.lastAcceptedContinuousYawDeg = sample.continuousYawDeg();
    }
  }

  /**
   * Replaces the measured module displacements with the displacements the modules would have had if
   * none of them were slipping.
   *
   * <p>Each module's displacement is the sum of a rotational component, which is fixed by the
   * change in heading and the module's location, and a translational component, which is common to
   * all four modules when the robot is tracking cleanly. A slipping wheel rolls farther than it
   * carries the chassis, so it inflates its own translational component; the smallest of the four
   * is the one least contaminated by slip. Attributing that one to every module discards the
   * slipped distance instead of integrating it.
   *
   * <p>Skipping the update entirely would not discard anything: the pose estimator's baseline only
   * advances when it is given a sample, so the next accepted sample's delta would span the skid and
   * reintroduce every slipped meter.
   *
   * <p>This recovers the true chassis displacement exactly as long as at least one wheel is not
   * slipping, and is a no-op when none of them are. It has two limitations. If all four wheels slip
   * together there is no clean reference and the correction can only partially help. And because it
   * assumes a bad wheel reports too much distance, a wheel that reports too little -- one that is
   * dragging, or whose encoder is miscalibrated -- becomes the reference and its deficit is spread
   * to the other three, which is worse than not correcting at all.
   *
   * <p>An alternative this method does not take is to use the second smallest translation as the
   * reference rather than the smallest. That would fix the under-reporting wheel, but it gives up
   * the case of three wheels slipping at once, which the smallest recovers exactly and the second
   * smallest degrades to worse than no correction.
   *
   * @param displacements the measured displacement of each module since the last accepted sample
   * @param dthetaRadians the change in the robot's heading over the same interval
   * @return the corrected displacement of each module
   */
  private Translation2d[] removeSkid(Translation2d[] displacements, double dthetaRadians) {
    Translation2d[] rotational = this.getRotationalComponents(dthetaRadians);

    Translation2d smallestTranslation = null;
    for (int moduleIndex = 0; moduleIndex < displacements.length; moduleIndex++) {
      Translation2d translational = displacements[moduleIndex].minus(rotational[moduleIndex]);
      if (smallestTranslation == null || translational.getNorm() < smallestTranslation.getNorm()) {
        smallestTranslation = translational;
      }
    }

    Translation2d[] corrected = new Translation2d[displacements.length];
    for (int moduleIndex = 0; moduleIndex < displacements.length; moduleIndex++) {
      corrected[moduleIndex] = smallestTranslation.plus(rotational[moduleIndex]);
    }
    return corrected;
  }

  /**
   * Returns the component of each module's motion that is due only to the robot rotating about its
   * center: the module's location rotated 90 degrees counterclockwise and scaled by the rotation.
   * This is the rotational term of the swerve inverse kinematics, and, because it is linear, it
   * works for displacements as well as velocities: given an angular velocity in radians per second,
   * it returns each module's rotational velocity in meters per second; given a change in heading in
   * radians, each module's rotational displacement in meters.
   *
   * <p>This is computed directly rather than with SwerveDriveKinematics, which RobotConfig
   * constructs anew each time it is requested and which would return each component as a speed and
   * a Rotation2d only for it to be converted back to a vector.
   *
   * @param rotation the angular velocity, in radians per second, or the change in heading, in
   *     radians
   * @return the rotational component of each module's velocity or displacement
   */
  private Translation2d[] getRotationalComponents(double rotation) {
    Translation2d[] rotational = new Translation2d[this.moduleLocations.length];
    for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
      rotational[moduleIndex] =
          new Translation2d(
              -rotation * this.moduleLocations[moduleIndex].getY(),
              rotation * this.moduleLocations[moduleIndex].getX());
    }
    return rotational;
  }
}
