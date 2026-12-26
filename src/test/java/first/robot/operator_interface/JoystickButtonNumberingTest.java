package first.robot.operator_interface;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * Tests that the joystick operator interfaces read the buttons by their number on the joystick,
 * which starts at 1. From 2027, WPILib numbers a joystick's buttons from 0; so, button 1 on the
 * joystick is WPILib's button 0. The simulator's keyboard joysticks have 4 buttons, which WPILib
 * numbers 0 to 3.
 */
class JoystickButtonNumberingTest {
  private static final int TRANSLATE_PORT = 0;
  private static final int ROTATE_PORT = 1;
  private static final int BUTTON_COUNT = 4;

  @BeforeAll
  static void initializeHAL() {
    assertTrue(HAL.initialize());
  }

  /** Connects a joystick with 4 buttons, none pressed, to each of the two ports. */
  @BeforeEach
  void connectFourButtonJoysticks() {
    for (int port : new int[] {TRANSLATE_PORT, ROTATE_PORT}) {
      DriverStationSim.setJoystickName(port, "Keyboard " + port);
      DriverStationSim.setJoystickAxesMaximumIndex(port, 2);
      DriverStationSim.setJoystickButtonsMaximumIndex(port, BUTTON_COUNT);
      for (int button = 0; button < BUTTON_COUNT; button++) {
        DriverStationSim.setJoystickButton(port, button, false);
      }
    }
    update();
  }

  private static void update() {
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  @Test
  void theFirstButtonOnTheJoystickIsButtonOne() {
    SimDualJoysticksOI oi = new SimDualJoysticksOI(TRANSLATE_PORT, ROTATE_PORT);

    // WPILib's button 0 is the first button on the joystick
    DriverStationSim.setJoystickButton(TRANSLATE_PORT, 0, true);
    DriverStationSim.setJoystickButton(ROTATE_PORT, 0, true);
    update();

    assertTrue(oi.getDriveToPoseButton().getAsBoolean()); // translate joystick's button 1
    assertTrue(oi.getMoveArmMiddlePositionTrigger().getAsBoolean()); // rotate joystick's button 1
    assertFalse(oi.getFieldRelativeButton().getAsBoolean()); // translate joystick's button 2
  }

  @Test
  void theFourthButtonOfAFourButtonJoystickCanBeRead() {
    SimDualJoysticksOI oi = new SimDualJoysticksOI(TRANSLATE_PORT, ROTATE_PORT);

    // WPILib's button 3 is the fourth and last button on the joystick
    DriverStationSim.setJoystickButton(TRANSLATE_PORT, 3, true);
    DriverStationSim.setJoystickButton(ROTATE_PORT, 3, true);
    update();

    assertTrue(oi.getLimitAccelerationAndVelocityButton().getAsBoolean()); // translate's button 4
    assertTrue(oi.getInterruptAll().getAsBoolean()); // rotate joystick's button 4
  }
}
