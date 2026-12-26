package first.lib.bfg;

import java.util.function.DoubleSupplier;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.Timer;

/**
 * Simulated BFG IO, which models the battery and the robot's wiring with known resistances.
 *
 * <p>The current drawn from the battery is the sum of the simulated motors' supply currents plus a
 * constant current for everything else (the robot controller, radio, etc.). The battery's terminal
 * voltage is its resting voltage less the voltage dropped across its internal resistance, and the
 * robot controller's voltage is the terminal voltage less the voltage dropped across the wiring.
 * The robot controller's simulated voltage is set to the latter; so, simulated motors see the
 * battery's voltage sag under load, and the energy monitor's resistance estimates can be checked
 * against the known resistances.
 *
 * <p>The resting voltage doesn't change as the battery discharges, and the motors' current is from
 * the previous robot loop since the BFG is updated before the motors.
 *
 * <p>The current that sets the voltages is filtered, with a time constant of a few robot loops. The
 * voltages are set once per robot loop, from the previous loop's current, while the simulated motor
 * controllers respond to them within a few milliseconds. A real battery has no such delay. Fed back
 * unfiltered, it made current-controlled motors (e.g., drive motors with TorqueCurrentFOC) draw and
 * regenerate about 200 A in alternate loops, swinging the voltage between about 8 V and 17 V. The
 * filtered current is also the BFG's reported current, so the voltages and the current stay
 * consistent for the energy monitor's resistance estimates. As a result, the energy monitor's
 * Unaccounted current (the BFG's current less the motors') shows transients while the motors'
 * current changes quickly; otherwise, it's the 3 A modeled for everything else.
 */
public class BFGIOSim implements BFGIO {
  private static final double RESTING_VOLTAGE_VOLTS = 12.8;
  private static final double BATTERY_RESISTANCE_OHMS = 0.015;
  private static final double WIRING_RESISTANCE_OHMS = 0.005;
  private static final double OTHER_LOADS_AMPS = 3.0;
  private static final double CAPACITY_AH = 18.0;
  private static final double CURRENT_FILTER_TIME_CONSTANT_SECS = 0.1;
  private static final double SECONDS_PER_HOUR = 3600.0;

  private final DoubleSupplier motorAmpsSupplier;

  private double dodAh = 0.0;
  private double dodWh = 0.0;
  private double lastTimestampSecs = -1.0;
  private double filteredCurrentAmps = OTHER_LOADS_AMPS;

  /**
   * Creates a new simulated BFG IO.
   *
   * @param motorAmpsSupplier supplies the sum of the simulated motors' supply currents in amps
   */
  public BFGIOSim(DoubleSupplier motorAmpsSupplier) {
    this.motorAmpsSupplier = motorAmpsSupplier;
  }

  @Override
  public void updateInputs(BFGIOInputs inputs) {
    double timestampSecs = Timer.getTimestamp();
    double periodSecs = lastTimestampSecs >= 0.0 ? timestampSecs - lastTimestampSecs : 0.0;

    // filter the current (refer to the class's comment)
    double unfilteredCurrentAmps = motorAmpsSupplier.getAsDouble() + OTHER_LOADS_AMPS;
    filteredCurrentAmps +=
        (unfilteredCurrentAmps - filteredCurrentAmps)
            * periodSecs
            / (CURRENT_FILTER_TIME_CONSTANT_SECS + periodSecs);
    double currentAmps = filteredCurrentAmps;

    double batteryVoltageVolts = RESTING_VOLTAGE_VOLTS - BATTERY_RESISTANCE_OHMS * currentAmps;
    double controllerVoltageVolts = batteryVoltageVolts - WIRING_RESISTANCE_OHMS * currentAmps;
    SystemcoreSim.setVInVoltage(Math.max(0.0, controllerVoltageVolts));

    if (lastTimestampSecs >= 0.0) {
      dodAh += currentAmps * periodSecs / SECONDS_PER_HOUR;
      dodWh += batteryVoltageVolts * currentAmps * periodSecs / SECONDS_PER_HOUR;
    }
    lastTimestampSecs = timestampSecs;

    inputs.connected = true;
    inputs.currentAmps = currentAmps;
    inputs.voltageVolts = batteryVoltageVolts;
    inputs.dodAh = dodAh;
    inputs.dodWh = dodWh;
    inputs.effectiveCapacityAh = CAPACITY_AH;
    inputs.remainingChargePercent = (CAPACITY_AH - dodAh) / CAPACITY_AH * 100.0;
    inputs.chargeState = "Discharge";
  }

  @Override
  public void updateBatteryInputs(BFGBatteryIOInputs inputs) {
    inputs.nickname = "Simulated";
    inputs.manufacturer = "Energizer";
    inputs.capacityAh = CAPACITY_AH;
    inputs.ratedCapacityAh = CAPACITY_AH;
  }

  @Override
  public void updateMatchInputs(BFGMatchIOInputs inputs) {
    // the simulated BFG doesn't summarize matches as the real one does; the inputs keep their
    // defaults
  }
}
