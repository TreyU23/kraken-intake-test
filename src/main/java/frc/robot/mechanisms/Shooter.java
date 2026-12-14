package frc.robot.mechanisms;

import static frc.robot.constants.ShooterConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * Mirage/BBot-style shooter mechanism with a closed-loop position hood and a closed-loop velocity
 * flywheel, each driven by a Kraken X60, using Commands v3.
 */
public final class Shooter implements Mechanism {
  private final TalonFX m_hood = new TalonFX(kHoodMotorId, kCANBus);
  private final TalonFX m_roller = new TalonFX(kFlywheelMotorId, kCANBus);

  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);
  private final VelocityVoltage m_vvRequest = new VelocityVoltage(0.0);
  private final VoltageOut m_voRequest = new VoltageOut(0.0);

  private double m_setPosition = kHoodStartingPosition.in(Rotations);
  private double m_setVelocity = 0.0;
  private boolean m_allowHighHood = true;

  private final Alert m_hoodTimeoutAlert =
      new Alert(
          "shooter-hood-timeout", "Shooter hood didn't reach its target in time", Alert.Level.MEDIUM);
  private final Alert m_flywheelTimeoutAlert =
      new Alert(
          "shooter-flywheel-timeout",
          "Shooter flywheel didn't reach target velocity in time",
          Alert.Level.MEDIUM);

  private final TelemetryTable m_telemetry = Telemetry.getTable("Shooter");
  private final ShooterSim m_sim;

  public Shooter() {
    rollerConfigs();
    hoodConfigs();

    m_hood.setPosition(m_setPosition);
    m_hood.setControl(m_pvRequest.withPosition(m_setPosition));

    m_sim = RobotBase.isSimulation() ? new ShooterSim(m_hood, m_roller) : null;
  }

  // ---------------------------------------------------------------------------------------------
  // Getters
  // ---------------------------------------------------------------------------------------------

  public Angle getHoodPosition() {
    return Rotations.of(m_hood.getPosition().getValueAsDouble());
  }

  public Angle getHoodTarget() {
    return Rotations.of(m_setPosition);
  }

  public AngularVelocity getFlywheelVelocity() {
    return RotationsPerSecond.of(m_roller.getVelocity().getValueAsDouble());
  }

  public AngularVelocity getFlywheelTarget() {
    return RotationsPerSecond.of(m_setVelocity);
  }

  public double getFlywheelPositionRotations() {
    return m_roller.getPosition().getValueAsDouble();
  }

  public double getHoodStator() {
    return m_hood.getStatorCurrent().getValueAsDouble();
  }

  public double getHoodSupply() {
    return m_hood.getSupplyCurrent().getValueAsDouble();
  }

  public double getShooterStator() {
    return m_roller.getStatorCurrent().getValueAsDouble();
  }

  public double getShooterSupply() {
    return m_roller.getSupplyCurrent().getValueAsDouble();
  }

  public boolean isHighHoodAllowed() {
    return m_allowHighHood;
  }

  public boolean isHoodAtTarget() {
    return isHoodNear(m_setPosition);
  }

  public boolean isFlywheelAtTarget() {
    return m_setVelocity > 0.0 && isFlywheelNear(m_setVelocity);
  }

  public boolean isReadyToShoot() {
    return isFlywheelAtTarget() && isHoodAtTarget();
  }

  // ---------------------------------------------------------------------------------------------
  // Direct control
  // ---------------------------------------------------------------------------------------------

  public void allowHighHood(boolean allowHigh) {
    m_allowHighHood = allowHigh;
    if (!m_allowHighHood) {
      setHoodPosition(kHoodStowPosition.in(Rotations));
    }
  }

  public void setHoodPosition(double pose) {
    m_setPosition = m_allowHighHood ? clampHood(pose) : kHoodStowPosition.in(Rotations);
    m_hood.setControl(m_pvRequest.withPosition(m_setPosition));
  }

  public void setVelocity(double velRps) {
    m_setVelocity = velRps;
    m_roller.setControl(m_vvRequest.withVelocity(m_setVelocity));
  }

  public void aimForDistance(double distanceMeters, boolean isFeedShot) {
    double velocity =
        isFeedShot ? kFeedVelocityTable.get(distanceMeters) : kShotVelocityTable.get(distanceMeters);
    double hoodPos =
        isFeedShot ? kFeedHoodTable.get(distanceMeters) : kShotHoodTable.get(distanceMeters);

    setHoodPosition(hoodPos);
    setVelocity(velocity);
  }

  public void stopRoller() {
    m_setVelocity = 0.0;
    m_roller.stopMotor();
  }

  public void stop() {
    stopRoller();
    m_hood.stopMotor();
  }

  public void holdCurrentHoodPosition() {
    m_setPosition = clampHood(m_hood.getPosition().getValueAsDouble());
    m_hood.setControl(m_pvRequest.withPosition(m_setPosition));
  }

  // ---------------------------------------------------------------------------------------------
  // Commands (Commands v3)
  // ---------------------------------------------------------------------------------------------

  public Command setHoodPositionCmd(Angle target) {
    double targetRot = target.in(Rotations);

    return run(coroutine -> {
          setHoodPosition(targetRot);
          double appliedTarget = m_setPosition;
          var result = coroutine.waitUntil(() -> isHoodNear(appliedTarget), kHoodMoveTimeout);
          m_hoodTimeoutAlert.set(result.timedOut());
        })
        .named("Shooter.SetHood[" + String.format("%.2f rot", targetRot) + "]");
  }

  public Command setVelocityCmd(AngularVelocity velocity) {
    double targetRps = velocity.in(RotationsPerSecond);

    return run(coroutine -> {
          setVelocity(targetRps);
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named("Shooter.SetVelocity[" + String.format("%.1f rps", targetRps) + "]");
  }

  public Command spinUpAndWaitCmd(AngularVelocity velocity) {
    double targetRps = velocity.in(RotationsPerSecond);

    return run(coroutine -> {
          setVelocity(targetRps);
          var result =
              coroutine.waitUntil(() -> isFlywheelNear(targetRps), kFlywheelSpinUpTimeout);
          m_flywheelTimeoutAlert.set(result.timedOut());
        })
        .named("Shooter.SpinUp[" + String.format("%.1f rps", targetRps) + "]");
  }

  public Command shootCmd(Angle hoodTarget, AngularVelocity flywheelTarget) {
    double hoodRot = hoodTarget.in(Rotations);
    double rps = flywheelTarget.in(RotationsPerSecond);

    return run(coroutine -> {
          setHoodPosition(hoodRot);
          setVelocity(rps);
          coroutine.park();
        })
        .whenExited(
            () -> {
              stopRoller();
              setHoodPosition(kHoodStowPosition.in(Rotations));
            })
        .named("Shooter.Shoot[" + String.format("%.2f rot, %.1f rps", hoodRot, rps) + "]");
  }

  public Command aimForDistanceCmd(DoubleSupplier distanceMeters, BooleanSupplier isFeedShot) {
    return runRepeatedly(
            () -> aimForDistance(distanceMeters.getAsDouble(), isFeedShot.getAsBoolean()))
        .whenExited(
            () -> {
              stopRoller();
              setHoodPosition(kHoodStowPosition.in(Rotations));
            })
        .named("Shooter.AimForDistance");
  }

  public Command setVoltageCmd(Voltage voltage) {
    double volts = voltage.in(Volts);

    return run(coroutine -> {
          m_setVelocity = 0.0;
          m_roller.setControl(m_voRequest.withOutput(volts));
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named("Shooter.SetVoltage[" + String.format("%.1f V", volts) + "]");
  }

  @Override
  public Command idle() {
    return run(coroutine -> {
          stopRoller();
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Shooter.Idle");
  }

  // ---------------------------------------------------------------------------------------------
  // Periodic & Sim
  // ---------------------------------------------------------------------------------------------

  public void periodic() {
    m_telemetry.log("Hood/PositionRot", getHoodPosition().in(Rotations));
    m_telemetry.log("Hood/TargetRot", getHoodTarget().in(Rotations));
    m_telemetry.log("Hood/AtTarget", isHoodAtTarget());
    m_telemetry.log("Hood/AllowHigh", m_allowHighHood);
    m_telemetry.log("Hood/AppliedVolts", m_hood.getMotorVoltage().getValueAsDouble());
    m_telemetry.log("Hood/StatorAmps", getHoodStator());
    m_telemetry.log("Hood/SupplyAmps", getHoodSupply());

    m_telemetry.log("Flywheel/VelocityRps", getFlywheelVelocity().in(RotationsPerSecond));
    m_telemetry.log("Flywheel/TargetRps", m_setVelocity);
    m_telemetry.log("Flywheel/AtTarget", isFlywheelAtTarget());
    m_telemetry.log("Flywheel/AppliedVolts", m_roller.getMotorVoltage().getValueAsDouble());
    m_telemetry.log("Flywheel/StatorAmps", getShooterStator());
    m_telemetry.log("Flywheel/SupplyAmps", getShooterSupply());

    m_telemetry.log("ReadyToShoot", isReadyToShoot());

    List<Command> running = getRunningCommands();
    m_telemetry.log("ActiveCommand", running.isEmpty() ? "none" : running.get(0).name());
  }

  public void updateSim(double dtSeconds) {
    if (m_sim != null) {
      m_sim.update(dtSeconds);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Configs & helpers
  // ---------------------------------------------------------------------------------------------

  private boolean isHoodNear(double targetRot) {
    return Math.abs(m_hood.getPosition().getValueAsDouble() - targetRot)
        <= kHoodTolerance.in(Rotations);
  }

  private boolean isFlywheelNear(double targetRps) {
    return Math.abs(m_roller.getVelocity().getValueAsDouble() - targetRps)
        <= kFlywheelTolerance.in(RotationsPerSecond);
  }

  private static double clampHood(double rotations) {
    return Math.max(
        kHoodMinPosition.in(Rotations), Math.min(kHoodMaxPosition.in(Rotations), rotations));
  }

  private void rollerConfigs() {
    TalonFXConfigurator config = m_roller.getConfigurator();

    config.apply(
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(kFlywheelSupplyLimit.in(Amps))
            .withStatorCurrentLimit(kFlywheelStatorLimit.in(Amps))
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimitEnable(true));

    config.apply(
        new Slot0Configs()
            .withKS(kFlywheelS)
            .withKP(kFlywheelP)
            .withKI(kFlywheelI)
            .withKD(kFlywheelD)
            .withKV(kFlywheelV));

    config.apply(new FeedbackConfigs().withSensorToMechanismRatio(kFlywheelGearRatio));
    config.apply(
        new MotorOutputConfigs()
            .withInverted(kFlywheelInverted)
            .withNeutralMode(NeutralModeValue.Coast));
  }

  private void hoodConfigs() {
    TalonFXConfigurator config = m_hood.getConfigurator();

    config.apply(
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(kHoodSupplyLimit.in(Amps))
            .withStatorCurrentLimit(kHoodStatorLimit.in(Amps))
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimitEnable(true));

    config.apply(
        new SoftwareLimitSwitchConfigs()
            .withForwardSoftLimitThreshold(kHoodMaxPosition.in(Rotations))
            .withReverseSoftLimitThreshold(kHoodMinPosition.in(Rotations))
            .withForwardSoftLimitEnable(true)
            .withReverseSoftLimitEnable(true));

    config.apply(
        new Slot0Configs()
            .withKP(kHoodP)
            .withKI(kHoodI)
            .withKD(kHoodD)
            .withKS(kHoodS));

    config.apply(new FeedbackConfigs().withSensorToMechanismRatio(kHoodGearRatio));
    config.apply(
        new MotorOutputConfigs()
            .withInverted(kHoodInverted)
            .withNeutralMode(NeutralModeValue.Brake));
  }
}
