package first.lib.subsystem;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * Tests that a fault can be reported again after it is cleared. From WPILib 2027, an alert's id
 * must be unique; so, an alert for a cleared fault has to be closed, or reporting the fault again
 * throws an AlertException, which crashes the robot program.
 */
class FaultReporterTest {
  private static final FaultReporter reporter = FaultReporter.getInstance();

  @BeforeAll
  static void initializeHAL() {
    assertTrue(HAL.initialize());
    RobotState.observeUserProgramStarting();
  }

  @Test
  void aFaultCanBeReportedAgainAfterAllFaultsAreCleared() {
    reporter.registerSystemCheck("ClearAll", Commands.none(), new Trigger(() -> false));
    reporter.addFault("ClearAll", "a fault that is still there", false);

    // the clear-all command is a runOnce, whose action runs when the command is initialized
    reporter.getClearAllFaultsCommand().initialize();
    assertEquals(0, reporter.getFaults("ClearAll").size());

    assertDoesNotThrow(() -> reporter.addFault("ClearAll", "a fault that is still there", false));
    assertEquals(1, reporter.getFaults("ClearAll").size());
  }

  @Test
  void aSystemCheckCanReportTheSameFaultEachTimeItRuns() {
    AtomicBoolean runCheck = new AtomicBoolean(false);
    // each run of the system check starts by clearing the subsystem's faults
    reporter.registerSystemCheck(
        "Checked",
        Commands.runOnce(() -> reporter.addFault("Checked", "a check that fails", false)),
        new Trigger(runCheck::get));
    setEnabled(true);

    for (int run = 0; run < 2; run++) {
      runCheck.set(true);
      assertDoesNotThrow(() -> CommandScheduler.getInstance().run());
      assertDoesNotThrow(() -> CommandScheduler.getInstance().run());
      runCheck.set(false);
      CommandScheduler.getInstance().run();
      assertEquals(1, reporter.getFaults("Checked").size(), "run " + run);
    }
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
    assertEquals(enabled, RobotBase.isEnabled());
  }
}
