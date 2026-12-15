package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.kCANBus;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.constants.IntakeConstants.*;

@Logged()
public final class Intake implements Mechanism {
  private final TalonFX m_arm = new TalonFX(Arm.kMotorID, kCANBus);
  private final TalonFX m_roller = new TalonFX(Roller.kMotorID, kCANBus);

  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);
  private final VoltageOut m_voRequest = new VoltageOut(0.0);

  private double m_setPosition = 0.0;
  private double m_setVoltage = 0.0;

  public Intake() {
    armConfigs();
    rollerConfigs();

    m_arm.setPosition(Units.degreesToRotations(Arm.kStartingPosition));
  }

  // Arm positions are in degrees everywhere in this class; the TalonFX itself uses rotations.
  public double getPosition() {
    return Units.rotationsToDegrees(m_arm.getPosition().getValueAsDouble());
  }

  public double getVelocity() {
    return m_roller.getVelocity().getValueAsDouble();
  }

  public double getArmStator() {
    return m_arm.getStatorCurrent().getValueAsDouble();
  }

  public double getArmSupply() {
    return m_arm.getSupplyCurrent().getValueAsDouble();
  }

  public double getRollerStator() {
    return m_roller.getStatorCurrent().getValueAsDouble();
  }

  public double getRollerSupply() {
    return m_roller.getSupplyCurrent().getValueAsDouble();
  }

  public double getSetPosition() {
    return m_setPosition;
  }

  public boolean atSetpoint() {
    return MathUtil.isNear(m_setPosition, getPosition(), Arm.kTolerance);
  }

  public void setPosition(double position) {
    m_setPosition = Math.clamp(position, Arm.kReverseLimit, Arm.kForwardLimit);
    m_arm.setControl(m_pvRequest.withPosition(Units.degreesToRotations(m_setPosition)));
  }

  public void setVoltage(double volts) {
    m_setVoltage = volts;
    m_roller.setControl(m_voRequest.withOutput(m_setVoltage));
  }

  public void stopRoller() {
    m_setVoltage = 0.0;
    m_roller.stopMotor();
  }

  public Command setPositionCmd(double position) {
    return run(coroutine -> {
      setPosition(position);
      coroutine.park();
    })
        .whenExited(() -> setPosition(Arm.kHomePosition))
        .named("Intake setPositionCmd" + Double.toString(position));
  }

  public Command setVoltageCmd(double voltage) {
    return run(coroutine -> {
      setVoltage(voltage);
      coroutine.park();
    })
        .whenExited(() -> stopRoller())
        .named("Intake setVoltageCmd" + Double.toString(voltage));
  }

  public Command setIntakeCmd(double position, double voltage) {
    // Don't fork setPositionCmd and setVoltageCmd here: both require Intake, so the second cancels the first.
    return run(coroutine -> {
      setPosition(position);
      setVoltage(voltage);
      coroutine.park();
    })
        .whenExited(() -> {
          setPosition(Arm.kHomePosition);
          stopRoller();
        })
        .named("Intake setIntakeCmd" + Double.toString(position) + Double.toString(voltage));
  }

  private void armConfigs() {
    TalonFXConfigurator config = m_arm.getConfigurator();

    config.apply(new CurrentLimitsConfigs()
        .withStatorCurrentLimit(Arm.kStatorLimit)
        .withSupplyCurrentLimit(Arm.kSupplyLimit)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimitEnable(true));

    config.apply(new Slot0Configs()
        .withKP(Arm.kP)
        .withKI(Arm.kI)
        .withKD(Arm.kD)
        .withKG(Arm.kG)
        .withGravityType(GravityTypeValue.Arm_Cosine));

    config.apply(new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitThreshold(Units.degreesToRotations(Arm.kForwardLimit))
        .withReverseSoftLimitThreshold(Units.degreesToRotations(Arm.kReverseLimit))
        .withForwardSoftLimitEnable(true)
        .withReverseSoftLimitEnable(true));

    config.apply(new FeedbackConfigs()
        .withSensorToMechanismRatio(Arm.kGearRatio));

    config.apply(new MotorOutputConfigs()
        .withInverted(Arm.kInvertedValue)
        .withNeutralMode(NeutralModeValue.Brake));
  }

  private void rollerConfigs() {
    TalonFXConfigurator config = m_roller.getConfigurator();

    config.apply(new CurrentLimitsConfigs()
        .withStatorCurrentLimit(Roller.kStatorLimit)
        .withSupplyCurrentLimit(Roller.kSupplyLimit)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimitEnable(true));

    config.apply(new MotorOutputConfigs()
        .withInverted(Roller.kInvertedValue)
        .withNeutralMode(NeutralModeValue.Coast));
  }
}
