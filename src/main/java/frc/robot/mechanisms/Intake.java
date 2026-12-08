package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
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
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * Intake with a pivot (closed-loop position) and a roller (open-loop voltage), each driven by a
 * Kraken X60.
 *
 * <p>Every command here requires this mechanism, so only one runs at a time. That works because
 * the TalonFX keeps running its last control request after a command ends: once the pivot reaches
 * a setpoint, it keeps holding it on-board while other intake commands (or the idle command) run,
 * since none of them touch the pivot unless they're moving it somewhere new.
 */
public final class Intake implements Mechanism {
  private final TalonFX m_pivotMotor = new TalonFX(kPivotMotorId, kCANBus);
  private final TalonFX m_rollerMotor = new TalonFX(kRollerMotorId, kCANBus);

  private final PositionVoltage m_pivotRequest = new PositionVoltage(0).withSlot(0);
  private final VoltageOut m_rollerRequest = new VoltageOut(0);

  private final StatusSignal<Angle> m_pivotPosition = m_pivotMotor.getPosition();
  private final StatusSignal<AngularVelocity> m_pivotVelocity = m_pivotMotor.getVelocity();
  private final StatusSignal<Voltage> m_pivotVoltage = m_pivotMotor.getMotorVoltage();
  private final StatusSignal<Current> m_pivotCurrent = m_pivotMotor.getStatorCurrent();
  private final StatusSignal<Angle> m_rollerPosition = m_rollerMotor.getPosition();
  private final StatusSignal<AngularVelocity> m_rollerVelocity = m_rollerMotor.getVelocity();
  private final StatusSignal<Voltage> m_rollerVoltage = m_rollerMotor.getMotorVoltage();
  private final StatusSignal<Current> m_rollerCurrent = m_rollerMotor.getStatorCurrent();

  private final Alert m_pivotTimeoutAlert =
      new Alert(
          "intake-pivot-timeout",
          "Intake pivot didn't reach its target in time",
          Alert.Level.MEDIUM);

  private final TelemetryTable m_telemetry = Telemetry.getTable("Intake");

  /** Physics model for the two Krakens; null on a real robot. */
  private final IntakeSim m_sim;

  public Intake() {
    applyConfig(m_pivotMotor, pivotConfig(), "pivot");
    applyConfig(m_rollerMotor, rollerConfig(), "roller");

    // Seed the encoder with the pivot's known resting angle at boot.
    m_pivotMotor.setPosition(kPivotStartingAngle.in(Rotations));

    m_sim = RobotBase.isSimulation() ? new IntakeSim(m_pivotMotor, m_rollerMotor) : null;

    setDefaultCommand(idle());
  }

  // ---------------------------------------------------------------------------------------------
  // Commands
  // ---------------------------------------------------------------------------------------------

  /**
   * Moves the pivot to an angle. Finishes once the pivot is within tolerance; the TalonFX keeps
   * holding that angle afterward. If the pivot isn't there within {@link
   * frc.robot.constants.IntakeConstants#kPivotMoveTimeout}, the command ends anyway and raises a
   * Driver Station alert, so a jam can't stall an auto.
   *
   * @param target pivot angle (0 = horizontal); clamped to the soft limits
   */
  public Command setPositionCmd(Angle target) {
    double targetRotations = clampToSoftLimits(target);

    return run(coroutine -> {
          setPivotTarget(targetRotations);
          var result = coroutine.waitUntil(() -> isPivotNear(targetRotations), kPivotMoveTimeout);
          m_pivotTimeoutAlert.set(result.timedOut());
        })
        .named("Intake.SetPosition[" + formatDegrees(targetRotations) + "]");
  }

  /**
   * Runs the roller at a fixed voltage until canceled, then stops the roller. Doesn't touch the
   * pivot, so it stays wherever it was last sent.
   *
   * @param voltage roller voltage; positive is intake direction
   */
  public Command setVoltageCmd(Voltage voltage) {
    double volts = voltage.in(Volts);

    return run(coroutine -> {
          setRollerVolts(volts);
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named("Intake.SetVoltage[" + formatVolts(volts) + "]");
  }

  /**
   * Sends the pivot to an angle and runs the roller at a voltage at the same time. Runs until
   * canceled; on exit the roller stops and the pivot keeps holding its target.
   *
   * @param target pivot angle (0 = horizontal); clamped to the soft limits
   * @param voltage roller voltage; positive is intake direction
   */
  public Command setPositionAndVoltageCmd(Angle target, Voltage voltage) {
    double targetRotations = clampToSoftLimits(target);
    double volts = voltage.in(Volts);

    return run(coroutine -> {
          setPivotTarget(targetRotations);
          setRollerVolts(volts);
          coroutine.park();
        })
        .whenExited(this::stopRoller)
        .named(
            "Intake.SetPositionAndVoltage["
                + formatDegrees(targetRotations)
                + ", "
                + formatVolts(volts)
                + "]");
  }

  /**
   * Default command: stops the roller and leaves the pivot alone, so it keeps holding its last
   * setpoint. Lowest priority, so any other intake command can take over.
   */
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
  // Periodic hooks (called by Robot)
  // ---------------------------------------------------------------------------------------------

  /** Pulls fresh sensor data. Call once per loop, before the scheduler runs. */
  public void refreshSignals() {
    BaseStatusSignal.refreshAll(
        m_pivotPosition,
        m_pivotVelocity,
        m_pivotVoltage,
        m_pivotCurrent,
        m_rollerPosition,
        m_rollerVelocity,
        m_rollerVoltage,
        m_rollerCurrent);
  }

  /**
   * Makes the pivot hold wherever it is right now. Called while disabled, so that enabling never
   * snaps the pivot back to an old setpoint if it was moved by hand.
   */
  public void holdCurrentPivotAngle() {
    double here = m_pivotPosition.getValueAsDouble();
    setPivotTarget(
        Math.max(
            kPivotReverseLimit.in(Rotations), Math.min(kPivotForwardLimit.in(Rotations), here)));
  }

  /** Publishes intake state under /Telemetry/Intake. */
  public void logTelemetry() {
    m_telemetry.log("Pivot/AngleDeg", getPivotAngle().in(Degrees));
    m_telemetry.log("Pivot/TargetDeg", getPivotTarget().in(Degrees));
    m_telemetry.log("Pivot/AtTarget", isPivotNear(m_pivotRequest.Position));
    m_telemetry.log("Pivot/VelocityDegPerSec", m_pivotVelocity.getValueAsDouble() * 360.0);
    m_telemetry.log("Pivot/AppliedVolts", m_pivotVoltage.getValueAsDouble());
    m_telemetry.log("Pivot/StatorAmps", m_pivotCurrent.getValueAsDouble());
    m_telemetry.log("Roller/VelocityRps", getRollerVelocityRps());
    m_telemetry.log("Roller/AppliedVolts", getRollerAppliedVolts());
    m_telemetry.log("Roller/StatorAmps", m_rollerCurrent.getValueAsDouble());

    List<Command> running = getRunningCommands();
    m_telemetry.log("ActiveCommand", running.isEmpty() ? "none" : running.get(0).name());
  }

  /** Steps the physics model. Only does anything in simulation. */
  public void updateSim(double dtSeconds) {
    if (m_sim != null) {
      m_sim.update(dtSeconds);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------------------------

  public Angle getPivotAngle() {
    return Rotations.of(m_pivotPosition.getValueAsDouble());
  }

  /** Last pivot setpoint sent to the TalonFX. */
  public Angle getPivotTarget() {
    return Rotations.of(m_pivotRequest.Position);
  }

  public double getRollerVelocityRps() {
    return m_rollerVelocity.getValueAsDouble();
  }

  public double getRollerAppliedVolts() {
    return m_rollerVoltage.getValueAsDouble();
  }

  /** Roller angle in rotations; used to draw the spinning roller. */
  public double getRollerPositionRotations() {
    return m_rollerPosition.getValueAsDouble();
  }

  // ---------------------------------------------------------------------------------------------
  // Hardware helpers
  // ---------------------------------------------------------------------------------------------

  private void setPivotTarget(double rotations) {
    m_pivotMotor.setControl(m_pivotRequest.withPosition(rotations));
  }

  private void setRollerVolts(double volts) {
    m_rollerMotor.setControl(m_rollerRequest.withOutput(volts));
  }

  private void stopRoller() {
    setRollerVolts(0.0);
  }

  private boolean isPivotNear(double targetRotations) {
    double current = m_pivotPosition.getValueAsDouble();
    return Math.abs(current - targetRotations) <= kPivotTolerance.in(Rotations);
  }

  /**
   * Clamps a target inside the soft limits. Without this, an out-of-range target could never be
   * reached and setPositionCmd would always time out.
   */
  private static double clampToSoftLimits(Angle target) {
    double rotations = target.in(Rotations);
    return Math.max(
        kPivotReverseLimit.in(Rotations), Math.min(kPivotForwardLimit.in(Rotations), rotations));
  }

  private static String formatDegrees(double rotations) {
    return String.format("%.1f deg", rotations * 360.0);
  }

  private static String formatVolts(double volts) {
    return String.format("%.1f V", volts);
  }

  private static TalonFXConfiguration pivotConfig() {
    var config = new TalonFXConfiguration();

    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = kPivotInverted;

    // Report position in pivot rotations instead of rotor rotations.
    config.Feedback.SensorToMechanismRatio = kPivotGearRatio;

    config.Slot0.kP = kPivotP;
    config.Slot0.kI = kPivotI;
    config.Slot0.kD = kPivotD;
    config.Slot0.kG = kPivotG;
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = kPivotForwardLimit.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = kPivotReverseLimit.in(Rotations);

    config.CurrentLimits.StatorCurrentLimit = kPivotStatorLimit.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    return config;
  }

  private static TalonFXConfiguration rollerConfig() {
    var config = new TalonFXConfiguration();

    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted = kRollerInverted;

    // Report velocity in roller rotations instead of rotor rotations.
    config.Feedback.SensorToMechanismRatio = kRollerGearRatio;

    config.CurrentLimits.StatorCurrentLimit = kRollerStatorLimit.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    return config;
  }

  /** Applies a config, retrying a few times since a single apply can fail on a busy bus. */
  private static void applyConfig(TalonFX motor, TalonFXConfiguration config, String label) {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; i++) {
      status = motor.getConfigurator().apply(config);
      if (status.isOK()) {
        return;
      }
    }
    System.err.println("Intake " + label + " config failed: " + status);
  }
}
