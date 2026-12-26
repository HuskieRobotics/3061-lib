package first.robot.operator_interface;

import first.lib.util.LoggedTunableBoolean;
import org.wpilib.command2.button.Trigger;

/**
 * OperatorDashboard is a class that implements the OperatorInterface. It is not a joystick,
 * controller, or physical button panel. Instead, it is a software-based dashboard with virtual
 * buttons. It is designed to be used by the operator on a handheld touchscreen running Elastic. For
 * a more sophisticated example, including implementing groups of buttons where only one may be
 * selected at a time, refer to the 2025 Huskie Robotics code base.
 */
public class OperatorDashboard implements OperatorInterface {
  // The readAndWrite argument must be true or else the dashboard will not work when tuning mode is
  // disabled. These are static, so that they are created once and shared by every operator
  // interface: OISelector creates a new one whenever the connected joysticks change, and WPILib
  // doesn't publish a second tunable with the same name, which would then ignore the dashboard.
  public static final LoggedTunableBoolean enableVision =
      new LoggedTunableBoolean("operatorDashboard/Enable Vision", true, true);

  public static final LoggedTunableBoolean enablePrimaryIRSensors =
      new LoggedTunableBoolean("operatorDashboard/Enable Primary IR Sensors", true, true);

  public static final LoggedTunableBoolean autoSnapsEnabled =
      new LoggedTunableBoolean("operatorDashboard/Auto Snaps Enabled", true, true);

  public static final LoggedTunableBoolean simulateCollisionButton =
      new LoggedTunableBoolean("operatorDashboard/Simulate Collision", false, true);

  public OperatorDashboard() {}

  @Override
  public Trigger getVisionIsEnabledTrigger() {
    return new Trigger(() -> enableVision.get());
  }

  @Override
  public Trigger getEnablePrimaryIRSensorsTrigger() {
    return new Trigger(() -> enablePrimaryIRSensors.get());
  }

  @Override
  public Trigger getAutoSnapsEnabledTrigger() {
    return new Trigger(() -> autoSnapsEnabled.get());
  }

  @Override
  public Trigger getSimulateCollisionButton() {
    return new Trigger(() -> simulateCollisionButton.get());
  }
}
