package frc.robot.mechanisms;

import static frc.robot.constants.TurretConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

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
import java.util.List;
import java.util.OptionalDouble;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.Alert;

/**
 * Mirage-style turret mechanism ported to Commands v3.
 *
 * <p>Preserves Mirage's angle wrapping, nearest-branch selection within soft limits, piecewise
 * linear energy-chain backlash compensation, drivetrain-omega velocity feedforward, and
 * dual-CANcoder CRT boot zeroing.
 */
public final class Turret implements Mechanism {
  private final TalonFX m_motor = new TalonFX(kMotorId, kCANBus);
  private final CANcoder m_cancoder10T = new CANcoder(k10TCANCoderId, kCANBus);
  private final CANcoder m_cancoder11T = new CANcoder(k11TCANCoderId, kCANBus);

  private final DoubleSupplier m_drivetrainOmega;
  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);

  private double m_setpoint = kStartingAngle.in(Rotations);
  private double m_lastSetpoint = kStartingAngle.in(Rotations);
  private double m_lastBacklashOffset = 0.0;
  private double m_lastFeedForwardVolts = 0.0;
  private boolean m_targetReachable = true;
  private boolean m_crtZeroed = false;
  private double m_crtOutput = kStartingAngle.in(Rotations);

  private final Alert m_timeoutAlert =
      new Alert("turret-timeout", "Turret didn't reach its target in time", Alert.Level.MEDIUM);

  private final TelemetryTable m_telemetry = Telemetry.getTable("Turret");
  private final TurretSim m_sim;

  public Turret() {
    this(() -> 0.0);
  }

  public Turret(DoubleSupplier drivetrainOmegaRadPerSec) {
    m_drivetrainOmega = drivetrainOmegaRadPerSec;

    cancoderConfigs();
    motorConfigs();

    m_sim =
        RobotBase.isSimulation() ? new TurretSim(m_motor, m_cancoder10T, m_cancoder11T) : null;

    if (RobotBase.isSimulation()) {
      m_crtOutput = kStartingAngle.in(Rotations);
      m_crtZeroed = true;
    } else {
      OptionalDouble solved =
          solveCRT(
              m_cancoder10T.getAbsolutePosition().getValueAsDouble(),
              m_cancoder11T.getAbsolutePosition().getValueAsDouble());
      if (solved.isPresent()) {
        m_crtOutput = solved.getAsDouble();
        m_crtZeroed = true;
      } else {
        m_crtOutput = kStartingAngle.in(Rotations);
        m_crtZeroed = false;
      }
    }

    m_motor.setPosition(m_crtOutput);
    m_setpoint = clampToSoftLimits(m_crtOutput);
    m_lastSetpoint = m_setpoint;
    m_motor.setControl(m_pvRequest.withPosition(m_setpoint).withFeedForward(0.0));
  }

  // ---------------------------------------------------------------------------------------------
  // Getters
  // ---------------------------------------------------------------------------------------------

  public Angle getAngle() {
    return Rotations.of(m_motor.getPosition().getValueAsDouble());
  }

  public Angle getTargetAngle() {
    return Rotations.of(m_setpoint);
  }

  public double getPosition() {
    return m_motor.getPosition().getValueAsDouble();
  }

  public double getStator() {
    return m_motor.getStatorCurrent().getValueAsDouble();
  }

  public double getSupply() {
    return m_motor.getSupplyCurrent().getValueAsDouble();
  }

  public boolean atTarget() {
    return m_targetReachable && isNear(m_setpoint);
  }

  public boolean isTargetReachable() {
    return m_targetReachable;
  }

  public boolean isCRTZeroed() {
    return m_crtZeroed;
  }

  // ---------------------------------------------------------------------------------------------
  // Direct control
  // ---------------------------------------------------------------------------------------------

  public void setAngle(Angle targetAngle) {
    double targetRot = computeCommandedSetpoint(targetAngle.in(Rotations));
    applySetpoint(targetRot, 0.0);
  }

  public void setMotorRotation(double rawRotations) {
    m_targetReachable = true;
    m_lastBacklashOffset = 0.0;
    double clamped = clampToSoftLimits(rawRotations);
    m_lastSetpoint = clamped;
    applySetpoint(clamped, 0.0);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  public void holdCurrentAngle() {
    double clamped = clampToSoftLimits(getPosition());
    m_lastSetpoint = clamped;
    applySetpoint(clamped, 0.0);
  }

  // ---------------------------------------------------------------------------------------------
  // Commands (Commands v3)
  // ---------------------------------------------------------------------------------------------

  public Command setAngleCmd(Angle targetAngle) {
    return run(coroutine -> {
          setAngle(targetAngle);
          double appliedTarget = m_setpoint;
          var result = coroutine.waitUntil(() -> isNear(appliedTarget), kMoveTimeout);
          m_timeoutAlert.set(result.timedOut());
        })
        .named("Turret.SetAngle[" + String.format("%.1f deg", targetAngle.in(Degrees)) + "]");
  }

  public Command trackAngleCmd(Supplier<Angle> angleSupplier) {
    return runRepeatedly(
            () -> {
              double targetRot = computeCommandedSetpoint(angleSupplier.get().in(Rotations));
              double ffVolts =
                  (m_drivetrainOmega.getAsDouble() * kOmegaFeedForwardGain / (2.0 * Math.PI)) * kV;
              applySetpoint(targetRot, ffVolts);
            })
        .whenExited(() -> applySetpoint(m_setpoint, 0.0))
        .named("Turret.TrackAngle");
  }

  public Command setMotorRotationCmd(Angle rawTurretAngle) {
    double targetRot = clampToSoftLimits(rawTurretAngle.in(Rotations));

    return run(coroutine -> {
          setMotorRotation(targetRot);
          var result = coroutine.waitUntil(() -> isNear(targetRot), kMoveTimeout);
          m_timeoutAlert.set(result.timedOut());
        })
        .named(
            "Turret.SetMotorRotation[" + String.format("%.1f deg", targetRot * 360.0) + "]");
  }

  @Override
  public Command idle() {
    return run(coroutine -> {
          applySetpoint(m_setpoint, 0.0);
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Turret.Idle");
  }

  // ---------------------------------------------------------------------------------------------
  // Periodic & Sim
  // ---------------------------------------------------------------------------------------------

  public void periodic() {
    m_telemetry.log("AngleDeg", getAngle().in(Degrees));
    m_telemetry.log("AngleRot", getPosition());
    m_telemetry.log("TargetDeg", getTargetAngle().in(Degrees));
    m_telemetry.log("TargetRot", m_setpoint);
    m_telemetry.log("AtTarget", atTarget());
    m_telemetry.log("TargetReachable", m_targetReachable);
    m_telemetry.log("BacklashOffsetRot", m_lastBacklashOffset);
    m_telemetry.log("FeedForwardVolts", m_lastFeedForwardVolts);
    m_telemetry.log("VelocityDegPerSec", m_motor.getVelocity().getValueAsDouble() * 360.0);
    m_telemetry.log("AppliedVolts", m_motor.getMotorVoltage().getValueAsDouble());
    m_telemetry.log("StatorAmps", getStator());
    m_telemetry.log("SupplyAmps", getSupply());
    m_telemetry.log("CANCoder10TAbs", m_cancoder10T.getAbsolutePosition().getValueAsDouble());
    m_telemetry.log("CANCoder11TAbs", m_cancoder11T.getAbsolutePosition().getValueAsDouble());
    m_telemetry.log("CRTZeroed", m_crtZeroed);
    m_telemetry.log("CRTSolvedRot", m_crtOutput);

    List<Command> running = getRunningCommands();
    m_telemetry.log("ActiveCommand", running.isEmpty() ? "none" : running.get(0).name());
  }

  public void updateSim(double dtSeconds) {
    if (m_sim != null) {
      m_sim.update(dtSeconds);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Mirage turret math (public static for unit tests)
  // ---------------------------------------------------------------------------------------------

  public static double wrapAngle(double angleRotations) {
    double w = angleRotations - Math.floor(angleRotations);
    if (w >= 0.5) {
      w -= 1.0;
    }
    return w;
  }

  public record SetpointSelection(double setpointRotations, boolean reachable) {}

  public static SetpointSelection selectSetpoint(
      double wrappedSetpoint, double lastSetpoint, double reverseLimit, double forwardLimit) {
    double safeLast = Double.isFinite(lastSetpoint) ? lastSetpoint : 0.0;
    if (!Double.isFinite(reverseLimit)
        || !Double.isFinite(forwardLimit)
        || reverseLimit > forwardLimit) {
      return new SetpointSelection(safeLast, false);
    }

    safeLast = Math.max(reverseLimit, Math.min(forwardLimit, safeLast));
    if (!Double.isFinite(wrappedSetpoint)) {
      return new SetpointSelection(safeLast, false);
    }

    double minK = Math.ceil(reverseLimit - wrappedSetpoint);
    double maxK = Math.floor(forwardLimit - wrappedSetpoint);
    if (minK > maxK) {
      return new SetpointSelection(safeLast, false);
    }

    double nearestK = Math.rint(safeLast - wrappedSetpoint);
    double selectedK = Math.max(minK, Math.min(maxK, nearestK));
    double selected =
        Math.max(reverseLimit, Math.min(forwardLimit, wrappedSetpoint + selectedK));
    return new SetpointSelection(selected, true);
  }

  public static double backlashOffset(double targetRotations) {
    double delta = targetRotations - kChainNeutralRotations;
    double frac;
    if (delta >= kBacklashBandRotations) {
      frac = 1.0;
    } else if (delta <= -kBacklashBandRotations) {
      frac = -1.0;
    } else {
      frac = delta / kBacklashBandRotations;
    }
    return frac * kBacklashCompRotations;
  }

  public static OptionalDouble solveCRT(double enc10TAbsRot, double enc11TAbsRot) {
    if (!Double.isFinite(enc10TAbsRot) || !Double.isFinite(enc11TAbsRot)) {
      return OptionalDouble.empty();
    }

    double a = wrapPositiveUnit(enc10TAbsRot);
    double b = wrapPositiveUnit(enc11TAbsRot);

    int minWrap = (int) Math.floor(kCRTMinRangeRotations * k10TEncoderRatio) - 1;
    int maxWrap = (int) Math.ceil(kCRTMaxRangeRotations * k10TEncoderRatio) + 1;

    double bestAngle = Double.NaN;
    double bestError = Double.POSITIVE_INFINITY;

    for (int k = minWrap; k <= maxWrap; k++) {
      double candidate = (a + k) / k10TEncoderRatio;
      if (candidate < kCRTMinRangeRotations || candidate > kCRTMaxRangeRotations) {
        continue;
      }
      double predictedB = wrapPositiveUnit(candidate * k11TEncoderRatio);
      double diff = Math.abs(wrapAngle(predictedB - b));
      if (diff <= kCRTMatchToleranceRotations && diff < bestError) {
        bestError = diff;
        bestAngle = candidate;
      }
    }

    return Double.isNaN(bestAngle) ? OptionalDouble.empty() : OptionalDouble.of(bestAngle);
  }

  // ---------------------------------------------------------------------------------------------
  // Configs & helpers
  // ---------------------------------------------------------------------------------------------

  private double computeCommandedSetpoint(double requestedRotations) {
    double wrapped = wrapAngle(requestedRotations) + kOffsetRotations;
    SetpointSelection selection =
        selectSetpoint(
            wrapped, m_lastSetpoint, kMinAngle.in(Rotations), kMaxAngle.in(Rotations));

    m_targetReachable = selection.reachable();
    double baseSetpoint = selection.setpointRotations();
    m_lastSetpoint = baseSetpoint;

    double backlash = selection.reachable() ? backlashOffset(baseSetpoint) : 0.0;
    m_lastBacklashOffset = backlash;
    return clampToSoftLimits(baseSetpoint + backlash);
  }

  private void applySetpoint(double rotations, double feedForwardVolts) {
    m_setpoint = rotations;
    m_lastFeedForwardVolts = feedForwardVolts;
    m_motor.setControl(m_pvRequest.withPosition(m_setpoint).withFeedForward(feedForwardVolts));
  }

  private boolean isNear(double targetRot) {
    return Math.abs(getPosition() - targetRot) <= kTolerance.in(Rotations);
  }

  private static double clampToSoftLimits(double rotations) {
    return Math.max(kMinAngle.in(Rotations), Math.min(kMaxAngle.in(Rotations), rotations));
  }

  private static double wrapPositiveUnit(double rotations) {
    return rotations - Math.floor(rotations);
  }

  private void motorConfigs() {
    TalonFXConfigurator config = m_motor.getConfigurator();

    config.apply(
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(kStatorLimit.in(Amps))
            .withSupplyCurrentLimit(kSupplyLimit.in(Amps))
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimitEnable(true));

    config.apply(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS));

    config.apply(
        new SoftwareLimitSwitchConfigs()
            .withForwardSoftLimitThreshold(kMaxAngle.in(Rotations))
            .withReverseSoftLimitThreshold(kMinAngle.in(Rotations))
            .withForwardSoftLimitEnable(true)
            .withReverseSoftLimitEnable(true));

    config.apply(
        new FeedbackConfigs()
            .withSensorToMechanismRatio(kGearRatio)
            .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor));

    config.apply(
        new VoltageConfigs()
            .withPeakForwardVoltage(kPeakForwardVolts.in(Volts))
            .withPeakReverseVoltage(kPeakReverseVolts.in(Volts)));

    config.apply(
        new MotorOutputConfigs()
            .withInverted(kMotorInverted)
            .withNeutralMode(NeutralModeValue.Brake));
  }

  private void cancoderConfigs() {
    m_cancoder10T
        .getConfigurator()
        .apply(
            new MagnetSensorConfigs()
                .withMagnetOffset(k10TMagnetOffset)
                .withAbsoluteSensorDiscontinuityPoint(1.0)
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));

    m_cancoder11T
        .getConfigurator()
        .apply(
            new MagnetSensorConfigs()
                .withMagnetOffset(k11TMagnetOffset)
                .withAbsoluteSensorDiscontinuityPoint(1.0)
                .withSensorDirection(SensorDirectionValue.Clockwise_Positive));
  }
}
