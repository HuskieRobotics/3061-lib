package first.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.lib.energy.EnergyMonitor.EnergyMonitorInputs;
import first.lib.energy.EnergyMonitor.GroupInputs;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

/**
 * Tests that the energy monitor's inputs survive being logged and replayed, which is how energy is
 * recalculated from a match's log. When replaying, no motors are registered; so, the groups have to
 * be found from the log.
 */
class EnergyMonitorInputsTest {

  private static GroupInputs group(
      double amps, boolean atSupplyLimit, boolean atStatorLimit, int motorCount) {
    GroupInputs group = new GroupInputs();
    group.amps = amps;
    group.atSupplyLimit = atSupplyLimit;
    group.atStatorLimit = atStatorLimit;
    group.motorCount = motorCount;
    return group;
  }

  /** Logs the inputs, as on the robot, and returns the inputs that replaying the log restores. */
  private static EnergyMonitorInputs logAndReplay(EnergyMonitorInputs recorded) {
    LogTable log = new LogTable(0);
    recorded.toLog(log.getSubtable("Energy"));

    EnergyMonitorInputs replayed = new EnergyMonitorInputs();
    replayed.fromLog(log.getSubtable("Energy"));
    return replayed;
  }

  @Test
  void replayingFindsEveryGroupAndRestoresItsInputs() {
    EnergyMonitorInputs recorded = new EnergyMonitorInputs();
    recorded.controllerVoltageVolts = 11.9;
    recorded.groups.put("Drive", group(85.5, true, false, 4));
    recorded.groups.put("Steer", group(6.25, false, false, 4));
    recorded.groups.put("Arm", group(-2.5, false, true, 1));

    EnergyMonitorInputs replayed = logAndReplay(recorded);

    assertEquals(11.9, replayed.controllerVoltageVolts);
    assertEquals(Set.of("Arm", "Drive", "Steer"), replayed.groups.keySet());
    for (String name : recorded.groups.keySet()) {
      GroupInputs expected = recorded.groups.get(name);
      GroupInputs actual = replayed.groups.get(name);
      assertEquals(expected.amps, actual.amps, name);
      assertEquals(expected.atSupplyLimit, actual.atSupplyLimit, name);
      assertEquals(expected.atStatorLimit, actual.atStatorLimit, name);
      assertEquals(expected.motorCount, actual.motorCount, name);
    }
  }

  @Test
  void eachReplayedLoopReplacesTheGroupsInputs() {
    EnergyMonitorInputs recorded = new EnergyMonitorInputs();
    recorded.groups.put("Drive", group(85.5, true, false, 4));
    LogTable log = new LogTable(0);
    EnergyMonitorInputs replayed = new EnergyMonitorInputs();
    recorded.toLog(log.getSubtable("Energy"));
    replayed.fromLog(log.getSubtable("Energy"));

    // the next loop: the drive motors are no longer limited
    recorded.groups.put("Drive", group(20.0, false, false, 4));
    recorded.toLog(log.getSubtable("Energy"));
    replayed.fromLog(log.getSubtable("Energy"));

    assertEquals(20.0, replayed.groups.get("Drive").amps);
    assertEquals(false, replayed.groups.get("Drive").atSupplyLimit);
  }
}
