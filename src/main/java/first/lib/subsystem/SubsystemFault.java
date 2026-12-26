// derived from FRC Team 3015's AdvancedSubsystem framework

package first.lib.subsystem;

import java.util.Objects;
import org.wpilib.system.Timer;

public class SubsystemFault {
  public final String description;
  public final double timestamp;
  public final boolean isWarning;

  public SubsystemFault(String description) {
    this(description, false);
  }

  public SubsystemFault(String description, boolean isWarning) {
    this.description = description;
    this.timestamp = Timer.getTimestamp();
    this.isWarning = isWarning;
  }

  @Override
  public boolean equals(Object other) {
    if (this == other) {
      return true;
    }

    if (other == null) {
      return false;
    }

    if (getClass() != other.getClass()) {
      return false;
    }

    SubsystemFault otherSubsystemFault = (SubsystemFault) other;

    return description.equals(otherSubsystemFault.description)
        && isWarning == otherSubsystemFault.isWarning;
  }

  @Override
  public int hashCode() {
    // consistent with equals, which ignores the time at which the fault was detected
    return Objects.hash(description, isWarning);
  }
}
