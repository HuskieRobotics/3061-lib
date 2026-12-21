package first.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

class OpModeCommandsTest {
  private static final Command AUTO = Commands.none().withName("Test Auto");
  private static final Command ROUTINE = Commands.none().withName("Test Routine");

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    OpModeCommands.add(RobotMode.AUTONOMOUS, "Test Auto", AUTO);
    OpModeCommands.add(RobotMode.UTILITY, "Test Group", "Test Routine", ROUTINE);
    RobotState.publishOpModes();
    DriverStationBackend.observeUserProgramStarting();
  }

  /** Returns the option that the Driver Station lists for the specified opmode. */
  private static OpModeOption findOption(RobotMode mode, String name) {
    return Arrays.stream(DriverStationSim.getOpModeOptions())
        .filter(option -> option.getMode() == mode && option.name.equals(name))
        .findFirst()
        .orElseThrow();
  }

  /** Selects the specified opmode on the Driver Station while the robot is disabled. */
  private static void select(RobotMode mode, String name) {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setOpMode(findOption(mode, name).id);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  @Test
  void theDriverStationListsEachOpModeUnderItsGroup() {
    assertEquals("", findOption(RobotMode.AUTONOMOUS, "Test Auto").group);
    assertEquals("Test Group", findOption(RobotMode.UTILITY, "Test Routine").group);
  }

  @Test
  void theSelectedAutoIsReportedWhileDisabled() {
    select(RobotMode.AUTONOMOUS, "Test Auto");

    assertFalse(RobotState.isEnabled());
    assertTrue(RobotState.isAutonomous());
    assertSame(AUTO, OpModeCommands.getSelected(RobotMode.AUTONOMOUS));
  }

  @Test
  void aSelectedOpModeIsOnlyReturnedForItsRobotMode() {
    select(RobotMode.UTILITY, "Test Routine");

    assertSame(ROUTINE, OpModeCommands.getSelected(RobotMode.UTILITY));
    assertNull(OpModeCommands.getSelected(RobotMode.AUTONOMOUS));
  }
}
