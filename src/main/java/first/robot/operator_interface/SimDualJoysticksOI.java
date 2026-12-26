// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.operator_interface;

import org.wpilib.command2.button.CommandJoystick;
import org.wpilib.command2.button.Trigger;

/** Class for controlling the robot with two joysticks. */
public class SimDualJoysticksOI extends OperatorDashboard {
  private final CommandJoystick translateJoystick;
  private final CommandJoystick rotateJoystick;

  public SimDualJoysticksOI(int translatePort, int rotatePort) {
    translateJoystick = new CommandJoystick(translatePort);
    rotateJoystick = new CommandJoystick(rotatePort);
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

  // translation joystick

  @Override
  public double getTranslateX() {
    return -translateJoystick.getY();
  }

  @Override
  public double getTranslateY() {
    return -translateJoystick.getX();
  }

  @Override
  public Trigger getDriveToPoseButton() {
    return translateButton(1);
  }

  @Override
  public Trigger getFieldRelativeButton() {
    return translateButton(2);
  }

  @Override
  public Trigger getResetPoseToVisionButton() {
    return translateButton(3);
  }

  @Override
  public Trigger getLimitAccelerationAndVelocityButton() {
    return translateButton(4);
  }

  // rotation joystick

  @Override
  public double getRotate() {
    return -rotateJoystick.getX();
  }

  @Override
  public Trigger getMoveArmMiddlePositionTrigger() {
    return rotateButton(1);
  }

  @Override
  public Trigger getMoveArmHighPositionTrigger() {
    return rotateButton(2);
  }

  @Override
  public Trigger getClearAllFaults() {
    return rotateButton(2).and(rotateButton(3));
  }

  @Override
  public Trigger getInterruptAll() {
    return rotateButton(4);
  }
}
