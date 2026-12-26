package first.lib.swerve_drivetrain;

// FIXME: delete this class and its test once SystemCore's IMU has been characterized (#202). It's
// only needed because the IMU's units and axes aren't known yet. After characterization, either
// remove SystemCore's impact entries, or convert its readings with the measured units and axes, as
// is done for the Pigeon.

/**
 * Measures the robot's horizontal acceleration, in g, with an accelerometer whose mounting and
 * units aren't known, such as SystemCore's onboard IMU.
 *
 * <p>While the robot is disabled, it's still, so the accelerometer measures only gravity. The
 * average of those readings is the reference: its direction is vertical, in the accelerometer's
 * axes, and its size is 1 g, in the accelerometer's units. The horizontal acceleration is the part
 * of a reading perpendicular to the reference, divided by the reference's size. Gravity is entirely
 * vertical, so this needs neither gravity's sign nor how the accelerometer is mounted.
 *
 * <p>The reference is kept while the robot is enabled; so, this assumes that the robot stays level
 * while it's enabled. Tilting by an angle adds the sine of that angle, in g: about 0.26 g at 15°.
 */
final class HorizontalAccelerationEstimator {
  // the fraction of each disabled reading that is added to the reference; at 50 Hz, the reference
  // follows a change in about a second
  private static final double REFERENCE_SMOOTHING = 0.02;

  private double referenceX = 0.0;
  private double referenceY = 0.0;
  private double referenceZ = 0.0;
  private boolean hasReference = false;

  /**
   * Updates the reference, if the robot is disabled, and returns the horizontal acceleration.
   *
   * @param x the acceleration along the accelerometer's x axis, in its units
   * @param y the acceleration along the accelerometer's y axis, in its units
   * @param z the acceleration along the accelerometer's z axis, in its units
   * @param enabled whether the robot is enabled; the reference is updated only while it isn't
   * @return the horizontal acceleration (g), or 0 until the robot has been disabled with the
   *     accelerometer reporting
   */
  double update(double x, double y, double z, boolean enabled) {
    boolean reporting = x != 0.0 || y != 0.0 || z != 0.0;
    if (!enabled && reporting) {
      if (this.hasReference) {
        this.referenceX += REFERENCE_SMOOTHING * (x - this.referenceX);
        this.referenceY += REFERENCE_SMOOTHING * (y - this.referenceY);
        this.referenceZ += REFERENCE_SMOOTHING * (z - this.referenceZ);
      } else {
        this.referenceX = x;
        this.referenceY = y;
        this.referenceZ = z;
        this.hasReference = true;
      }
    }

    double oneG = this.getOneG();
    if (oneG == 0.0) {
      return 0.0;
    }

    // remove the part of the reading along the vertical; what remains is horizontal
    double vertical = (x * this.referenceX + y * this.referenceY + z * this.referenceZ) / oneG;
    double horizontalX = x - vertical * this.referenceX / oneG;
    double horizontalY = y - vertical * this.referenceY / oneG;
    double horizontalZ = z - vertical * this.referenceZ / oneG;
    return Math.sqrt(
            horizontalX * horizontalX + horizontalY * horizontalY + horizontalZ * horizontalZ)
        / oneG;
  }

  /**
   * Returns the size of 1 g in the accelerometer's units, as measured while the robot was disabled.
   *
   * @return 1 g in the accelerometer's units, or 0 until the robot has been disabled with the
   *     accelerometer reporting
   */
  double getOneG() {
    return Math.sqrt(
        this.referenceX * this.referenceX
            + this.referenceY * this.referenceY
            + this.referenceZ * this.referenceZ);
  }
}
