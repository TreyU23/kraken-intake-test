package frc.robot.constants;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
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
 * Constants for the intake: a pivot (closed-loop position) and a roller (open-loop voltage), each
 * on a Kraken X60.
 *
 * <p>Defaults are set up for two bare Krakens on a bench. Before running on a real intake, set
 * {@link #kPivotArmAttached} to true and check the gear ratios, limits, and starting angle.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------------------------------------------------------------------------------------
  // CAN
  // ---------------------------------------------------------------------------------------------

  /** Systemcore CAN port the Krakens are wired to. Use new CANBus("name") for a CANivore. */
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  public static final int kPivotMotorId = 20;
  public static final int kRollerMotorId = 21;

  // ---------------------------------------------------------------------------------------------
  // Bench vs. real intake
  // ---------------------------------------------------------------------------------------------

  /**
   * False for bare motors on a bench, true once the pivot drives a real arm.
   *
   * <p>This turns the gravity feedforward (kG) on or off, and turns gravity on or off in the
   * simulation. Leaving kG on with no arm attached pushes the pivot about 2 degrees off target,
   * which is outside {@link #kPivotTolerance}, so setPositionCmd would time out every time.
   */
  public static final boolean kPivotArmAttached = false;

  // ---------------------------------------------------------------------------------------------
  // Pivot (position control)
  // ---------------------------------------------------------------------------------------------

  /** Rotor rotations per pivot rotation (total gear reduction). */
  public static final double kPivotGearRatio = 25.0;

  public static final InvertedValue kPivotInverted = InvertedValue.CounterClockwise_Positive;

  /**
   * Angle the pivot is resting at when the robot boots. 0 = horizontal, 90 = straight up. The
   * encoder is seeded with this value, so on a real intake it must match where the arm rests.
   */
  public static final Angle kPivotStartingAngle = Degrees.of(90.0);

  public static final Angle kPivotForwardLimit = Degrees.of(95.0);
  public static final Angle kPivotReverseLimit = Degrees.of(-5.0);

  /** How close the pivot must be to its target for setPositionCmd to finish. */
  public static final Angle kPivotTolerance = Degrees.of(2.0);

  /** setPositionCmd gives up (and raises an alert) if the pivot isn't there by then. */
  public static final Time kPivotMoveTimeout = Seconds.of(1.5);

  public static final Angle kPivotStowedAngle = Degrees.of(90.0);
  public static final Angle kPivotMidAngle = Degrees.of(45.0);
  public static final Angle kPivotDeployedAngle = Degrees.of(0.0);

  // Slot 0 gains. Units: volts per pivot rotation of error, volts per pivot rotation/s, volts.
  // Picked from a step-response model of a Kraken X60 (FOC) on a 25:1, 3 kg, 0.35 m arm with a
  // 40 A stator limit: settles 90 degrees in about 0.35 s with no overshoot, on the arm or bare.
  public static final double kPivotP = 40.0;
  public static final double kPivotI = 0.0;
  public static final double kPivotD = 0.5;

  /** Volts to hold the arm horizontal. From the same model; re-tune on the real arm. */
  private static final double kPivotGWithArm = 0.26;

  public static final double kPivotG = kPivotArmAttached ? kPivotGWithArm : 0.0;

  public static final Current kPivotStatorLimit = Amps.of(40.0);
  public static final Current kPivotSupplyLimit = Amps.of(20.0);

  // ---------------------------------------------------------------------------------------------
  // Roller (voltage control)
  // ---------------------------------------------------------------------------------------------

  /** Rotor rotations per roller rotation. */
  public static final double kRollerGearRatio = 3.0;

  public static final InvertedValue kRollerInverted = InvertedValue.CounterClockwise_Positive;

  /** Kept low for bench testing. Raise for a real intake once it's proven out. */
  public static final Current kRollerStatorLimit = Amps.of(40.0);

  public static final Current kRollerSupplyLimit = Amps.of(30.0);

  public static final Voltage kRollerIntakeVoltage = Volts.of(8.0);
  public static final Voltage kRollerEjectVoltage = Volts.of(-6.0);

  // ---------------------------------------------------------------------------------------------
  // Simulation model (only used in simulation)
  // ---------------------------------------------------------------------------------------------

  public static final double kSimArmLengthMeters = 0.35;
  public static final double kSimArmMassKg = 3.0;

  /** Hard stops in the sim, a little outside the soft limits. */
  public static final Angle kSimArmMinAngle = Degrees.of(-10.0);

  public static final Angle kSimArmMaxAngle = Degrees.of(100.0);

  /** Roller moment of inertia at the roller shaft, kg*m^2. */
  public static final double kSimRollerMoi = 0.001;
}
