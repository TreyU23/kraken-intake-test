package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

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
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * Intake mechanism with a closed-loop position pivot and an open-loop voltage roller, each driven
 * by a Kraken X60, using Commands v3.
 */
public final class Intake implements Mechanism {
  private final TalonFX m_pivotMotor = new TalonFX(kPivotMotorId, kCANBus);
  private final TalonFX m_rollerMotor = new TalonFX(kRollerMotorId, kCANBus);

  private final PositionVoltage m_pvRequest = new PositionVoltage(0.0);
  private final VoltageOut m_voRequest = new VoltageOut(0.0);

  private double m_setPosition = kPivotStartingAngle.in(Rotations);
  private double m_setVoltage = 0.0;

  private final Alert m_pivotTimeoutAlert =
      new Alert(
          "intake-pivot-timeout",
          "Intake pivot didn't reach its target in time",
          Alert.Level.MEDIUM);

  private final TelemetryTable m_telemetry = Telemetry.getTable("Intake");
  private final IntakeSim m_sim;

  public Intake() {
    pivotConfigs();
    rollerConfigs();

    m_pivotMotor.setPosition(m_setPosition);
    m_pivotMotor.setControl(m_pvRequest.withPosition(m_setPosition));

    m_sim = RobotBase.isSimulation() ? new IntakeSim(m_pivotMotor, m_rollerMotor) : null;
  }

  // ---------------------------------------------------------------------------------------------
  // Getters
  // ---------------------------------------------------------------------------------------------

  public Angle getPivotAngle() {
    return Rotations.of(m_pivotMotor.getPosition().getValueAsDouble());
  }

  public Angle getPivotTarget() {
    return Rotations.of(m_setPosition);
  }

  public double getPivotVelocityRps() {
    return m_pivotMotor.getVelocity().getValueAsDouble();
  }

  public double getPivotStator() {
    return m_pivotMotor.getStatorCurrent().getValueAsDouble();
  }

  public double getPivotSupply() {
    return m_pivotMotor.getSupplyCurrent().getValueAsDouble();
  }

  public double getRollerVelocityRps() {
    return m_rollerMotor.getVelocity().getValueAsDouble();
  }

  public double getRollerAppliedVolts() {
    return m_rollerMotor.getMotorVoltage().getValueAsDouble();
  }

  public double getRollerPositionRotations() {
    return m_rollerMotor.getPosition().getValueAsDouble();
  }

  public double getRollerStator() {
    return m_rollerMotor.getStatorCurrent().getValueAsDouble();
  }

  public double getRollerSupply() {
    return m_rollerMotor.getSupplyCurrent().getValueAsDouble();
  }

  public boolean atSetpoint() {
    return isPivotNear(m_setPosition);
  }

  // ---------------------------------------------------------------------------------------------
  // Direct control
  // ---------------------------------------------------------------------------------------------

  public void setPivotPosition(Angle target) {
    m_setPosition = clampRotations(target.in(Rotations));
    m_pivotMotor.setControl(m_pvRequest.withPosition(m_setPosition));
  }

  public void setRollerVoltage(double volts) {
    m_setVoltage = volts;
    m_rollerMotor.setControl(m_voRequest.withOutput(m_setVoltage));
  }

  public void stopRoller() {
    setRollerVoltage(0.0);
  }

  public void holdCurrentPivotAngle() {
    m_setPosition = clampRotations(m_pivotMotor.getPosition().getValueAsDouble());
    m_pivotMotor.setControl(m_pvRequest.withPosition(m_setPosition));
  }

  // ---------------------------------------------------------------------------------------------
  // Commands (Commands v3)
  // ---------------------------------------------------------------------------------------------

  public Command setPositionCmd(Angle target) {
    double targetRot = clampRotations(target.in(Rotations));

    return run(coroutine -> {
          setPivotPosition(Rotations.of(targetRot));
          var result = coroutine.waitUntil(() -> isPivotNear(targetRot), kPivotMoveTimeout);
          m_pivotTimeoutAlert.set(result.timedOut());
        })
        .named("Intake.SetPosition[" + String.format("%.1f deg", targetRot * 360.0) + "]");
  }

  public Command setVoltageCmd(Voltage voltage) {
    double volts = voltage.in(Volts);

    return run(coroutine -> {
          setRollerVoltage(volts);
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named("Intake.SetVoltage[" + String.format("%.1f V", volts) + "]");
  }

  public Command setPositionAndVoltageCmd(Angle target, Voltage voltage) {
    double targetRot = clampRotations(target.in(Rotations));
    double volts = voltage.in(Volts);

    return run(coroutine -> {
          setPivotPosition(Rotations.of(targetRot));
          setRollerVoltage(volts);
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named(
            "Intake.SetPositionAndVoltage["
                + String.format("%.1f deg, %.1f V", targetRot * 360.0, volts)
                + "]");
  }

  @Override
  public Command idle() {
    return run(coroutine -> {
          stopRoller();
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  // ---------------------------------------------------------------------------------------------
  // Periodic & Sim
  // ---------------------------------------------------------------------------------------------

  public void periodic() {
    m_telemetry.log("Pivot/AngleDeg", getPivotAngle().in(Degrees));
    m_telemetry.log("Pivot/TargetDeg", getPivotTarget().in(Degrees));
    m_telemetry.log("Pivot/AtTarget", atSetpoint());
    m_telemetry.log("Pivot/VelocityDegPerSec", getPivotVelocityRps() * 360.0);
    m_telemetry.log("Pivot/AppliedVolts", m_pivotMotor.getMotorVoltage().getValueAsDouble());
    m_telemetry.log("Pivot/StatorAmps", getPivotStator());
    m_telemetry.log("Pivot/SupplyAmps", getPivotSupply());

    m_telemetry.log("Roller/VelocityRps", getRollerVelocityRps());
    m_telemetry.log("Roller/AppliedVolts", getRollerAppliedVolts());
    m_telemetry.log("Roller/StatorAmps", getRollerStator());
    m_telemetry.log("Roller/SupplyAmps", getRollerSupply());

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

  private boolean isPivotNear(double targetRot) {
    return Math.abs(m_pivotMotor.getPosition().getValueAsDouble() - targetRot)
        <= kPivotTolerance.in(Rotations);
  }

  private static double clampRotations(double rotations) {
    return Math.max(
        kPivotReverseLimit.in(Rotations), Math.min(kPivotForwardLimit.in(Rotations), rotations));
  }

  private void pivotConfigs() {
    TalonFXConfigurator config = m_pivotMotor.getConfigurator();

    config.apply(
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(kPivotStatorLimit.in(Amps))
            .withSupplyCurrentLimit(kPivotSupplyLimit.in(Amps))
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimitEnable(true));

    config.apply(
        new Slot0Configs()
            .withKP(kPivotP)
            .withKI(kPivotI)
            .withKD(kPivotD)
            .withKG(kPivotG)
            .withGravityType(GravityTypeValue.Arm_Cosine));

    config.apply(
        new SoftwareLimitSwitchConfigs()
            .withForwardSoftLimitThreshold(kPivotForwardLimit.in(Rotations))
            .withReverseSoftLimitThreshold(kPivotReverseLimit.in(Rotations))
            .withForwardSoftLimitEnable(true)
            .withReverseSoftLimitEnable(true));

    config.apply(new FeedbackConfigs().withSensorToMechanismRatio(kPivotGearRatio));
    config.apply(
        new MotorOutputConfigs()
            .withInverted(kPivotInverted)
            .withNeutralMode(NeutralModeValue.Brake));
  }

  private void rollerConfigs() {
    TalonFXConfigurator config = m_rollerMotor.getConfigurator();

    config.apply(
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(kRollerStatorLimit.in(Amps))
            .withSupplyCurrentLimit(kRollerSupplyLimit.in(Amps))
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimitEnable(true));

    config.apply(new FeedbackConfigs().withSensorToMechanismRatio(kRollerGearRatio));
    config.apply(
        new MotorOutputConfigs()
            .withInverted(kRollerInverted)
            .withNeutralMode(NeutralModeValue.Coast));
  }
}
