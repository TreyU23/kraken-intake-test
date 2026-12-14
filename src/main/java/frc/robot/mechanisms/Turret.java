package frc.robot.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.constants.TurretConstants;
import frc.robot.constants.TurretConstants.CANCoder;
import yams.units.EasyCRT;
import yams.units.EasyCRTConfig;

@Logged()
public class Turret implements Mechanism {
  private final TalonFX m_motor = new TalonFX(TurretConstants.kMotorID, TurretConstants.kCANBus);
  private final TalonFXConfigurator m_config = m_motor.getConfigurator();

  private final CANcoder m_canCoder10T = new CANcoder(CANCoder.k10TID, TurretConstants.kCANBus);
  private final CANcoder m_canCoder11T = new CANcoder(CANCoder.k11TID, TurretConstants.kCANBus);

  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);

  private DoubleSupplier m_drivetrainOmega;
  private double m_setpoint = 0.0;
  private double m_lastSetpoint;

  public Turret(DoubleSupplier drivetrainOmega) {
    m_drivetrainOmega = drivetrainOmega;
    CANCoderConfigs();
    motorConfigs();

    m_motor.getConfigurator().setPosition(0.0);
  }

  public double getStator() {
    return m_motor.getStatorCurrent().getValueAsDouble();
  }

  public double getSupply() {
    return m_motor.getSupplyCurrent().getValueAsDouble();
  }

  public double getPosition() {
    return m_motor.getPosition().getValueAsDouble();
  }

  public void setPosition(double angleRadians) {
    m_setpoint = wrapAngle(angleRadians / (2.0 * Math.PI)) + TurretConstants.kOffset;
    m_setpoint = chooseSetpoint(m_setpoint, m_lastSetpoint);
    m_setpoint += backlashOffset(m_setpoint);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  public boolean atTarget() {
    return MathUtil.isNear(m_setpoint, getPosition(), TurretConstants.kTolerance);
  }

  public Command turretAdjustCmd(double position) {
    return runRepeatedly(() -> setPosition(m_setpoint + position))
        .named("Turret turretAdjustCmd");
  }

  private void motorConfigs() {
    m_config.apply(new CurrentLimitsConfigs()
        .withStatorCurrentLimit(TurretConstants.kStatorLimit)
        .withSupplyCurrentLimit(TurretConstants.kSupplyLimit)
        .withStatorCurrentLimitEnable(true)
        .withSupplyCurrentLimitEnable(true));

    m_config.apply(new Slot0Configs()
        .withKP(TurretConstants.kP));

    m_config.apply(new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(TurretConstants.kForwardLimit)
        .withReverseSoftLimitEnable(true)
        .withReverseSoftLimitThreshold(TurretConstants.kReverseLimit));

    m_config.apply(new FeedbackConfigs().withSensorToMechanismRatio(TurretConstants.kGearRatio)
        .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor));

    m_config.apply(new VoltageConfigs()
        .withPeakForwardVoltage(TurretConstants.kPeakForwardVolts)
        .withPeakReverseVoltage(TurretConstants.kPeakReverseVolts));

    m_config.apply(new MotorOutputConfigs()
        .withNeutralMode(NeutralModeValue.Brake));
  }

  private void CANCoderConfigs() {
    m_canCoder10T.getConfigurator().apply(new MagnetSensorConfigs()
        .withMagnetOffset(CANCoder.k10TMagnetOffset)
        .withAbsoluteSensorDiscontinuityPoint(1)
        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

    m_canCoder11T.getConfigurator().apply(new MagnetSensorConfigs()
        .withMagnetOffset(CANCoder.k11TMagnetOffset)
        .withAbsoluteSensorDiscontinuityPoint(1)
        .withSensorDirection(SensorDirectionValue.Clockwise_Positive));
  }

  public void periodic() {
    Voltage feedForward = Voltage
        .ofBaseUnits((m_drivetrainOmega.getAsDouble() * 1.1 / (2.0 * Math.PI)) * TurretConstants.kV, Volts);

    m_motor.setControl(m_pvRequest.withPosition(m_setpoint).withFeedForward(feedForward));

    m_lastSetpoint = m_setpoint;
  }

  private double backlashOffset(double target) {
    double delta = target - TurretConstants.kChainNeutral;
    double band = TurretConstants.kBacklashBand;
    double frac;

    if (delta >= band)
      frac = 1.0;
    else if (delta <= -band)
      frac = -1.0;
    else
      frac = delta / band; // linear ramp through neutral

    return frac * TurretConstants.kBacklashComp;
  }

  public double wrapAngle(double angleRotations) {
    double w = angleRotations - Math.floor(angleRotations);
    if (w >= 0.5)
      w -= 1.0;
    return w;
  }

  public double chooseSetpoint(double wrappedSetpoint, double lastSetpoint) {
    double best = Double.NaN;
    double bestAbsErr = Double.POSITIVE_INFINITY;

    for (int k = -1; k <= 1; k++) {
      double candidate = wrappedSetpoint + k;

      if (candidate < TurretConstants.kReverseLimit || candidate > TurretConstants.kForwardLimit)
        continue;
      double err = candidate - lastSetpoint;
      double absErr = Math.abs(err);

      if (absErr < bestAbsErr) {
        bestAbsErr = absErr;
        best = candidate;
      }
    }

    if (Double.isNaN(best)) {
      best = Math.clamp(wrappedSetpoint, TurretConstants.kReverseLimit, TurretConstants.kForwardLimit);
    }

    return best;
  }
}
