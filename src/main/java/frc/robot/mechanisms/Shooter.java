package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.kCANBus;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.util.MathUtil;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.constants.ShooterConstants.Hood;
import frc.robot.constants.ShooterConstants.Roller;

@Logged()
public final class Shooter implements Mechanism {
  private final TalonFX m_hood = new TalonFX(Hood.kMotorID, kCANBus);
  private final TalonFX m_roller = new TalonFX(Roller.kMotorID, kCANBus);

  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);
  private final VelocityVoltage m_vvRequest = new VelocityVoltage(0.0);

  private double m_setPosition = 0.0;
  private double m_setVelocity = 0.0;

  private boolean m_allowHighHood = true;

  public Shooter() {
    rollerConfigs();
    hoodConfigs();
  }

  public double getPosition() {
    return m_hood.getPosition().getValueAsDouble();
  }

  public double getVelocity() {
    return m_roller.getVelocity().getValueAsDouble();
  }

  public double getHoodStator() {
    return m_hood.getStatorCurrent().getValueAsDouble();
  }

  public double getHoodSupply() {
    return m_hood.getSupplyCurrent().getValueAsDouble();
  }

  public double getRollerStator() {
    return m_roller.getStatorCurrent().getValueAsDouble();
  }

  public double getRollerSupply() {
    return m_roller.getSupplyCurrent().getValueAsDouble();
  }

  public boolean atSetpoint() {
    return MathUtil.isNear(m_setPosition, getPosition(), Hood.kTolerance);
  }

  public void setPosition(double position) {
    m_setPosition = Math.clamp(position, Hood.kReverseLimit, Hood.kForwardLimit);
    m_hood.setControl(m_pvRequest.withPosition(m_setPosition));
  }

  public void setVelocity(double velocity) {
    m_setVelocity = velocity;
    m_roller.setControl(m_vvRequest.withVelocity(m_setVelocity));
  }

  public void stopRoller() {
    m_roller.stopMotor();
  }

  public Command setPositionCmd(double position) {
    return run(coroutine -> {
      if (m_allowHighHood) {
        setPosition(position);
      } else {
        setPosition(0.0);
      }

      coroutine.waitUntil(() -> atSetpoint());
    })
        .whenExited(() -> setPosition(0.0))
        .named("Shooter setPositionCmd" + Double.toString(position));
  }

  public Command setVelocityCmd(double velocity) {
    return run(coroutine -> {
      setVelocity(velocity);
      coroutine.park();
    })
        .whenExited(() -> stopRoller())
        .named("Shooter setVoltageCmd" + Double.toString(velocity));
  }

  public Command setShooterCmd(double position, double velocity) {
    return run(coroutine -> {
      coroutine.fork(setPositionCmd(position));
      coroutine.fork(setVelocityCmd(velocity));
      coroutine.park();
    })
        .named("Shooter setShooterCmd" + Double.toString(position) + Double.toString(velocity));
  }

  public Command shooterAdjustCmd(double position, double velocity) {
    return run(coroutine -> {
      coroutine.fork(setPositionCmd(m_setPosition + position));
      coroutine.fork(setVelocityCmd(m_setVelocity + velocity));
      coroutine.park();
    })
        .named("Shooter shooterAdjustCmd" + Double.toString(position) + Double.toString(velocity));
  }

  private void rollerConfigs() {
    TalonFXConfigurator config = m_roller.getConfigurator();

    config.apply(new CurrentLimitsConfigs()
        .withSupplyCurrentLimit(Roller.kSupplyLimit)
        .withStatorCurrentLimit(Roller.kStatorLimit)
        .withSupplyCurrentLimitEnable(true)
        .withStatorCurrentLimitEnable(true));

    config.apply(new Slot0Configs()
        .withKS(Roller.kS)
        .withKP(Roller.kP)
        .withKI(Roller.kI)
        .withKD(Roller.kD)
        .withKV(Roller.kV));

    config.apply(new MotorOutputConfigs()
        .withInverted(Roller.kInvertedValue)
        .withNeutralMode(NeutralModeValue.Coast));
  }

  private void hoodConfigs() {
    TalonFXConfigurator config = m_hood.getConfigurator();

    config.apply(new CurrentLimitsConfigs()
        .withStatorCurrentLimit(Hood.kStatorLimit)
        .withSupplyCurrentLimit(Hood.kSupplyLimit)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimitEnable(true));

    config.apply(new Slot0Configs()
        .withKP(Hood.kP)
        .withKI(Hood.kI)
        .withKD(Hood.kD)
        .withKS(Hood.kS));

    config.apply(new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitThreshold(Hood.kForwardLimit)
        .withReverseSoftLimitThreshold(Hood.kReverseLimit)
        .withForwardSoftLimitEnable(true)
        .withReverseSoftLimitEnable(true));

    config.apply(new MotorOutputConfigs()
        .withInverted(Hood.kInvertedValue)
        .withNeutralMode(NeutralModeValue.Brake));
  }
}
