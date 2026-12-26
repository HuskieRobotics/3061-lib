package first.lib.swerve_drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class ImpactDetectorTest {
  private static final double EPSILON = 1e-9;

  @Test
  void accelerationBelowTheStartIsNotAnImpact() {
    ImpactDetector detector = new ImpactDetector(1.5, 1.0);
    for (double g : new double[] {0.0, 0.8, 1.2, 1.49, 0.3}) {
      assertEquals(0.0, detector.update(g), EPSILON);
    }
    assertEquals(0, detector.getCount());
  }

  @Test
  void impactIsCountedWhenItStartsAndItsPeakIsReportedWhenItEnds() {
    ImpactDetector detector = new ImpactDetector(1.5, 1.0);
    assertEquals(0.0, detector.update(0.5), EPSILON);
    assertEquals(0.0, detector.update(1.6), EPSILON);
    assertEquals(1, detector.getCount());
    assertEquals(0.0, detector.update(1.9), EPSILON);
    assertEquals(0.0, detector.update(1.2), EPSILON);
    assertEquals(1.9, detector.update(0.4), EPSILON);
    assertEquals(0.0, detector.update(0.4), EPSILON);
    assertEquals(1, detector.getCount());
  }

  @Test
  void accelerationRingingAroundTheStartIsOneImpact() {
    ImpactDetector detector = new ImpactDetector(1.5, 1.0);
    for (double g : new double[] {1.6, 1.4, 1.7, 1.3, 1.55}) {
      detector.update(g);
    }
    assertEquals(1, detector.getCount());
    assertEquals(1.7, detector.update(0.9), EPSILON);
  }

  @Test
  void separateImpactsAreEachCounted() {
    ImpactDetector detector = new ImpactDetector(1.5, 1.0);
    detector.update(2.0);
    assertEquals(2.0, detector.update(0.5), EPSILON);
    detector.update(1.8);
    assertEquals(1.8, detector.update(0.5), EPSILON);
    assertEquals(2, detector.getCount());
  }

  @Test
  void endMustBeBelowStart() {
    assertThrows(IllegalArgumentException.class, () -> new ImpactDetector(1.0, 1.0));
  }
}
