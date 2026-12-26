// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.operator_interface;

import org.wpilib.command2.button.CommandJoystick;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

/**
 * Class for controlling the robot with two joysticks, 1 Xbox controller, and 1 operator button
 * panel.
 */
public class FullOperatorConsoleOI extends OperatorDashboard {
  private final CommandJoystick translateJoystick;

  private final CommandJoystick rotateJoystick;

  private final CommandXboxController operatorController;

  public FullOperatorConsoleOI(int translatePort, int rotatePort, int operatorControllerPort) {
    translateJoystick = new CommandJoystick(translatePort);
    rotateJoystick = new CommandJoystick(rotatePort);
    operatorController = new CommandXboxController(operatorControllerPort);
  }

  /**
   * Returns the trigger for the specified button of the translation joystick.
   *
   * @param number the button's number on the joystick, which starts at 1
   * @return the trigger for the button
   */
  private Trigger translateButton(int number) {
    // from 2027, WPILib numbers a joystick's buttons from 0
    return translateJoystick.getHID().button(number - 1);
  }

  /**
   * Returns the trigger for the specified button of the rotation joystick.
   *
   * @param number the button's number on the joystick, which starts at 1
   * @return the trigger for the button
   */
  private Trigger rotateButton(int number) {
    // from 2027, WPILib numbers a joystick's buttons from 0
    return rotateJoystick.getHID().button(number - 1);
  }

  // Translation Joystick
  @Override
  public double getTranslateX() {
    return -translateJoystick.getY();
  }

  @Override
  public double getTranslateY() {
    return -translateJoystick.getX();
  }

  @Override
  public Trigger getLock180Button() {
    return translateButton(2);
  }

  @Override
  public Trigger getSnakeDriveButton() {
    return translateButton(4);
  }

  @Override
  public Trigger getInterruptAll() {
    return translateButton(5);
  }

  @Override
  public Trigger getResetGyroButton() {
    return translateButton(8);
  }

  @Override
  public Trigger getFieldRelativeButton() {
    return translateButton(9);
  }

  // Rotation Joystick
  @Override
  public double getRotate() {
    return -rotateJoystick.getX();
  }

  @Override
  public Trigger getXStanceButton() {
    return rotateButton(4);
  }

  @Override
  public Trigger getResetPoseToVisionButton() {
    return rotateButton(5);
  }

  @Override
  public Trigger getCurrentPoseButton() {
    return rotateButton(6);
  }

  // Operator Controller
  @Override
  public Trigger getDrivetrainSystemTest() {
    return operatorController.view().and(operatorController.b());
  }

  @Override
  public Trigger getShooterSystemTest() {
    return operatorController.view().and(operatorController.menu());
  }

  @Override
  public Trigger getArmSystemTest() {
    return operatorController.view().and(operatorController.y());
  }

  @Override
  public Trigger getElevatorSystemTest() {
    return operatorController.view().and(operatorController.x());
  }

  @Override
  public Trigger getManipulatorSystemTest() {
    return operatorController.view().and(operatorController.a());
  }

  @Override
  public Trigger getClearAllFaults() {
    return operatorController.leftBumper().and(operatorController.rightBumper());
  }

  @Override
  public Trigger getCheckForFaults() {
    return operatorController.rightBumper();
  }
}
