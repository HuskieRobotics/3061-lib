package first.robot.subsystems.arm;

import org.wpilib.math.util.UnitConversions;
import org.wpilib.xrp.XRPServo;

public class ArmIOXRP implements ArmIO {

  private final XRPServo armMotor = new XRPServo(4);

  private double referenceAngleRotations = 0.0;

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.positionRotations = UnitConversions.degreesToRotations(armMotor.getAngle());
    inputs.angleMotorReferenceAngleRotations =
        UnitConversions.degreesToRotations(referenceAngleRotations);
  }

  @Override
  public void setAngleRotations(double angleRotations) {
    armMotor.setAngle(UnitConversions.rotationsToDegrees(angleRotations));
  }

  @Override
  public void setAngleMotorVoltage(double voltage) {
    // the XRP's arm is a servo, which is commanded to an angle and can't be driven by a voltage
  }
}
