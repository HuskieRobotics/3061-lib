package first.lib.swerve_drivetrain;

/**
 * Detects impacts in a series of acceleration magnitudes, counts them, and reports how hard each
 * one was.
 *
 * <p>An impact starts when the acceleration reaches the start threshold and ends when it falls
 * below the end threshold. The end threshold is lower than the start threshold so that one impact
 * whose acceleration rings around the start threshold is counted once.
 */
final class ImpactDetector {
  private final double startG;
  private final double endG;

  private long count = 0;
  private boolean inImpact = false;
  private double peakG = 0.0;

  /**
   * Creates an impact detector.
   *
   * @param startG the acceleration at which an impact starts (g)
   * @param endG the acceleration below which an impact ends (g); must be less than startG
   */
  ImpactDetector(double startG, double endG) {
    if (endG >= startG) {
      throw new IllegalArgumentException("an impact must end below the acceleration it starts at");
    }
    this.startG = startG;
    this.endG = endG;
  }

  /**
   * Adds the next acceleration.
   *
   * @param accelerationG the magnitude of the acceleration (g)
   * @return the largest acceleration of the impact that ended with this acceleration; 0 if no
   *     impact ended
   */
  double update(double accelerationG) {
    if (this.inImpact) {
      this.peakG = Math.max(this.peakG, accelerationG);
      if (accelerationG < this.endG) {
        this.inImpact = false;
        return this.peakG;
      }
    } else if (accelerationG >= this.startG) {
      this.inImpact = true;
      this.peakG = accelerationG;
      this.count++;
    }
    return 0.0;
  }

  /**
   * Returns the number of impacts that have started, which only increases.
   *
   * @return the number of impacts that have started
   */
  long getCount() {
    return this.count;
  }
}
