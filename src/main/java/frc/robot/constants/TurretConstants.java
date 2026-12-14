package frc.robot.constants;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/**
 * Constants for the Mirage-style turret: closed-loop position Kraken X60 with dual-CANcoder CRT
 * boot zeroing, angle wrapping, nearest-branch selection, drivetrain omega feedforward, and
 * piecewise-linear energy-chain backlash compensation.
 */
public final class TurretConstants {
  private TurretConstants() {}

  // ---------------------------------------------------------------------------------------------
  // CAN
  // ---------------------------------------------------------------------------------------------

  /** Systemcore CAN port the turret devices are wired to. Use new CANBus("name") for a CANivore. */
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  // Motor ID 22 avoids Intake's 20/21; CANcoders match Mirage's Left Turret 10T/11T IDs.
  public static final int kMotorId = 22;
  public static final int k10TCANCoderId = 26;
  public static final int k11TCANCoderId = 27;

  // ---------------------------------------------------------------------------------------------
  // Gearing, CRT, and limits (ported from Mirage's Left Turret)
  // ---------------------------------------------------------------------------------------------

  /** Rotor rotations per turret rotation: (5.75 * 44 / 12) = 21.0833. */
  public static final double kGearRatio = 5.75 * 44.0 / 12.0;

  public static final InvertedValue kMotorInverted = InvertedValue.CounterClockwise_Positive;

  /** Dual-CANcoder gear ratios for Chinese Remainder Theorem absolute zeroing. */
  public static final double k10TEncoderRatio = 5.75;

  public static final double k11TEncoderRatio = 5.75 * 10.0 / 11.0;

  public static final double k10TMagnetOffset = -0.739990234375;
  public static final double k11TMagnetOffset = -0.5087890625;

  public static final double kCRTMinRangeRotations = -0.8;
  public static final double kCRTMaxRangeRotations = 0.8;
  public static final double kCRTMatchToleranceRotations = 0.05;

  /** Soft limits in turret rotations (432 deg total travel, matching Mirage Left Turret). */
  public static final Angle kMinAngle = Rotations.of(-0.725);

  public static final Angle kMaxAngle = Rotations.of(0.475);
  public static final Angle kStartingAngle = Rotations.of(0.0);

  /** Target tolerance (rotations) and timeout for setAngleCmd. */
  public static final Angle kTolerance = Rotations.of(0.04);

  public static final Time kMoveTimeout = Seconds.of(1.5);

  // ---------------------------------------------------------------------------------------------
  // Gains, voltage cap, and current limits (from Mirage)
  // ---------------------------------------------------------------------------------------------

  public static final double kP = 100.0;
  public static final double kI = 0.0;
  public static final double kD = 0.0;
  public static final double kS = 0.5;
  public static final double kV = 0.12 * kGearRatio;

  /** Multiplier applied to drivetrain omega feedforward (from Mirage). */
  public static final double kOmegaFeedForwardGain = 1.1;

  public static final Voltage kPeakForwardVolts = Volts.of(4.0);
  public static final Voltage kPeakReverseVolts = Volts.of(-4.0);

  public static final Current kStatorLimit = Amps.of(30.0);
  public static final Current kSupplyLimit = Amps.of(15.0);

  // ---------------------------------------------------------------------------------------------
  // Mechanical offset & energy-chain backlash compensation (from Mirage Left Turret)
  // ---------------------------------------------------------------------------------------------

  public static final double kOffsetRotations = 0.003;
  public static final double kChainNeutralRotations = -0.13;
  public static final double kBacklashCompRotations = 0.008;
  public static final double kBacklashBandRotations = 0.015;

  // ---------------------------------------------------------------------------------------------
  // Simulation model (only used in simulation)
  // ---------------------------------------------------------------------------------------------

  /** Turret moment of inertia about its yaw axis, kg*m^2. */
  public static final double kSimMoi = 0.04;

  public static final double kSimBarrelLengthMeters = 0.25;
}
