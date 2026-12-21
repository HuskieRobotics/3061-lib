// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.operator_interface;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

/**
 * Class for controlling the robot with a single Xbox controller.
 *
 * <p>The NI Driver Station, which the robot uses, and the new Driver Station number an Xbox
 * controller's axes and buttons differently. The simulation uses the new Driver Station's layout.
 */
public class SingleHandheldOI extends OperatorDashboard {
  private final DoubleSupplier leftX;
  private final DoubleSupplier leftY;
  private final DoubleSupplier rightX;
  private final Trigger a;
  private final Trigger b;
  private final Trigger x;
  private final Trigger y;
  private final Trigger leftBumper;
  private final Trigger rightBumper;
  private final Trigger start;

  /**
   * Creates an operator interface for an Xbox controller in the NI Driver Station's layout, as on
   * the robot.
   *
   * @param port the controller's port on the Driver Station
   */
  public SingleHandheldOI(int port) {
    this(port, false);
  }

  /**
   * Creates an operator interface for an Xbox controller in either Driver Station's layout.
   *
   * @param port the controller's port on the Driver Station
   * @param newDriverStationLayout true for the new Driver Station's layout, as in simulation; false
   *     for the NI Driver Station's layout, as on the robot
   */
  public SingleHandheldOI(int port, boolean newDriverStationLayout) {
    if (newDriverStationLayout) {
      CommandXboxController controller = new CommandXboxController(port);
      // TeleopSwerve applies its own deadband, as it does on the robot
      controller.getController().setLeftXDeadband(0.0);
      controller.getController().setLeftYDeadband(0.0);
      controller.getController().setRightXDeadband(0.0);
      leftX = controller::getLeftX;
      leftY = controller::getLeftY;
      rightX = controller::getRightX;
      a = controller.a();
      b = controller.b();
      x = controller.x();
      y = controller.y();
      leftBumper = controller.leftBumper();
      rightBumper = controller.rightBumper();
      start = controller.menu(); // the new name for the Start button
    } else {
      CommandNiDsXboxController controller = new CommandNiDsXboxController(port);
      leftX = controller::getLeftX;
      leftY = controller::getLeftY;
      rightX = controller::getRightX;
      a = controller.a();
      b = controller.b();
      x = controller.x();
      y = controller.y();
      leftBumper = controller.leftBumper();
      rightBumper = controller.rightBumper();
      start = controller.start();
    }
  }

  @Override
  public double getTranslateX() {
    return -leftY.getAsDouble();
  }

  @Override
  public double getTranslateY() {
    return -leftX.getAsDouble();
  }

  @Override
  public double getRotate() {
    return -rightX.getAsDouble();
  }

  @Override
  public Trigger getFieldRelativeButton() {
    return b;
  }

  @Override
  public Trigger getResetGyroButton() {
    return start;
  }

  @Override
  public Trigger getXStanceButton() {
    return y;
  }

  @Override
  public Trigger getTranslationSlowModeButton() {
    return leftBumper;
  }

  @Override
  public Trigger getRotationSlowModeButton() {
    return rightBumper;
  }

  @Override
  public Trigger getLock180Button() {
    return a;
  }

  @Override
  public Trigger getSysIdDynamicForward() {
    return start.and(b);
  }

  @Override
  public Trigger getSysIdDynamicReverse() {
    return start.and(a);
  }

  @Override
  public Trigger getSysIdQuasistaticForward() {
    return start.and(y);
  }

  @Override
  public Trigger getSysIdQuasistaticReverse() {
    return start.and(x);
  }
}
