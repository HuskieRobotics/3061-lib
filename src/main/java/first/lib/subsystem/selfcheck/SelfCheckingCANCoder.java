// derived from FRC Team 3015's AdvancedSubsystem framework

package first.lib.subsystem.selfcheck;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import first.lib.RobotConfig;
import first.lib.subsystem.SubsystemFault;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Voltage;

public class SelfCheckingCANCoder implements SelfChecking {
  private final String label;
  private final CANcoder canCoder;
  private StatusSignal<Voltage> statusSignal;
  private final Debouncer connectedDebounce = new Debouncer(0.5);
  private final List<SubsystemFault> faults = new ArrayList<>();

  public SelfCheckingCANCoder(String label, CANcoder canCoder) {
    this.label = label;
    this.canCoder = canCoder;
    this.statusSignal = this.canCoder.getSupplyVoltage().clone();
  }

  @Override
  public List<SubsystemFault> checkForFaults() {
    faults.clear();

    // faults
    if (canCoder.getFault_Hardware().getValue() == Boolean.TRUE) {
      faults.add(new SubsystemFault(String.format("[%s]: Hardware fault detected", label)));
    }
    if (canCoder.getFault_BootDuringEnable().getValue() == Boolean.TRUE) {
      faults.add(new SubsystemFault(String.format("[%s]: Device booted while enabled", label)));
    }
    if (canCoder.getFault_BadMagnet().getValue() == Boolean.TRUE) {
      faults.add(new SubsystemFault(String.format("[%s]: Bad magnet", label)));
    }
    if (canCoder.getFault_Undervoltage().getValue() == Boolean.TRUE) {
      faults.add(
          new SubsystemFault(String.format("[%s]: Device supply voltage near brownout", label)));
    }
    if (canCoder.getFault_UnlicensedFeatureInUse().getValue() == Boolean.TRUE) {
      faults.add(new SubsystemFault(String.format("[%s]: Unlicensed feature in use", label)));
    }
    // a robot licensed for Phoenix Pro licenses its devices through a Season Pass
    if (RobotConfig.getInstance().getPhoenix6Licensed()
        && canCoder.getIsSeasonPassLicensed().getValue() == Boolean.FALSE) {
      faults.add(
          new SubsystemFault(
              String.format("[%s]: Not licensed for Phoenix Pro through a Season Pass", label)));
    }

    // sticky faults
    if (canCoder.getStickyFault_Hardware().getValue() == Boolean.TRUE) {
      faults.add(
          new SubsystemFault(String.format("[%s]: [STICKY] Hardware fault detected", label)));
    }
    if (canCoder.getStickyFault_BootDuringEnable().getValue() == Boolean.TRUE) {
      faults.add(
          new SubsystemFault(String.format("[%s]: [STICKY] Device booted while enabled", label)));
    }
    if (canCoder.getStickyFault_BadMagnet().getValue() == Boolean.TRUE) {
      faults.add(new SubsystemFault(String.format("[%s]: [STICKY] Bad magnet", label)));
    }
    if (canCoder.getStickyFault_Undervoltage().getValue() == Boolean.TRUE) {
      faults.add(
          new SubsystemFault(
              String.format("[%s]: [STICKY] Device supply voltage near brownout", label)));
    }
    if (canCoder.getStickyFault_UnlicensedFeatureInUse().getValue() == Boolean.TRUE) {
      faults.add(
          new SubsystemFault(String.format("[%s]: [STICKY] Unlicensed feature in use", label)));
    }

    this.statusSignal.refresh();
    if (!connectedDebounce.calculate(this.statusSignal.getStatus().isOK())) {
      faults.add(new SubsystemFault(String.format("[%s]: device is unreachable", label)));
    }

    return faults;
  }

  @Override
  public void clearStickyFaults() {
    canCoder.clearStickyFaults();
  }
}
