package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;

/**
 * Tests that FaultReporter checks the status only of CANivores: Systemcore's own CAN buses are
 * logged by AdvantageKit, and CANBus.getStatus blocks, so checking them too would add work for
 * nothing.
 */
class CANivoreDetectionTest {

  @Test
  void aCANivoreIsNamedByItsNameOrSerialNumber() {
    assertTrue(Phoenix6Util.isCANivore(new CANBus("canbus1")));
    assertTrue(Phoenix6Util.isCANivore(new CANBus("CANivore")));
    assertTrue(Phoenix6Util.isCANivore(new CANBus("1D8A5F6E3353385320202034170F01FF")));
    assertTrue(Phoenix6Util.isCANivore(new CANBus("*")));
  }

  @Test
  void systemcoresOwnCANBusesArentCANivores() {
    assertFalse(Phoenix6Util.isCANivore(new CANBus()));
    assertFalse(Phoenix6Util.isCANivore(new CANBus(CANPort.CAN_S0)));
    assertFalse(Phoenix6Util.isCANivore(new CANBus(CANPort.CAN_S2)));
    assertFalse(Phoenix6Util.isCANivore(new CANBus("can_s4")));
    assertFalse(Phoenix6Util.isCANivore(new CANBus(CANPort.CAN_D19)));
    assertFalse(Phoenix6Util.isCANivore(new CANBus("can0")));
  }
}
