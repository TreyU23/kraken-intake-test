package frc.robot.constants;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;

/**
 * Constants for the Mirage/BBot-style shooter: a closed-loop position hood and a closed-loop
 * velocity flywheel, each driven by a Kraken X60.
 */
public final class ShooterConstants {
  private ShooterConstants() {}

  // ---------------------------------------------------------------------------------------------
  // CAN
  // ---------------------------------------------------------------------------------------------

  /** Systemcore CAN port the Krakens are wired to. Use new CANBus("name") for a CANivore. */
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  // Matches Mirage's Left Shooter IDs (non-conflicting with Intake 20/21).
  public static final int kHoodMotorId = 14;
  public static final int kFlywheelMotorId = 15;

  // ---------------------------------------------------------------------------------------------
  // Hood (position control, in mechanism/motor rotations like Mirage)
  // ---------------------------------------------------------------------------------------------

  public static final double kHoodGearRatio = 1.0;
  public static final InvertedValue kHoodInverted = InvertedValue.Clockwise_Positive;

  public static final Angle kHoodMinPosition = Rotations.of(0.0);
  public static final Angle kHoodMaxPosition = Rotations.of(4.30);
  public static final Angle kHoodStartingPosition = Rotations.of(0.0);

  public static final Angle kHoodTolerance = Rotations.of(0.08);
  public static final Time kHoodMoveTimeout = Seconds.of(1.5);

  // Presets from Mirage's tuned shot and feed tables.
  public static final Angle kHoodStowPosition = Rotations.of(0.0);
  public static final Angle kHoodClosePosition = Rotations.of(0.40);
  public static final Angle kHoodMidPosition = Rotations.of(1.40);
  public static final Angle kHoodFarPosition = Rotations.of(2.53);
  public static final Angle kHoodFeedPosition = Rotations.of(3.50);

  // Slot 0 gains (kP/kS from Mirage; kD added so the hood settles without oscillation).
  public static final double kHoodP = 13.0;
  public static final double kHoodI = 0.0;
  public static final double kHoodD = 0.8;
  public static final double kHoodS = 0.25;

  public static final Current kHoodStatorLimit = Amps.of(40.0);
  public static final Current kHoodSupplyLimit = Amps.of(15.0);

  // ---------------------------------------------------------------------------------------------
  // Flywheel (velocity control, RPS)
  // ---------------------------------------------------------------------------------------------

  public static final double kFlywheelGearRatio = 1.0;
  public static final InvertedValue kFlywheelInverted = InvertedValue.Clockwise_Positive;

  public static final AngularVelocity kFlywheelTolerance = RotationsPerSecond.of(2.0);
  public static final Time kFlywheelSpinUpTimeout = Seconds.of(2.5);

  // Presets from Mirage's tuned shot and feed tables (RPS).
  public static final AngularVelocity kFlywheelCloseVelocity = RotationsPerSecond.of(44.36);
  public static final AngularVelocity kFlywheelMidVelocity = RotationsPerSecond.of(52.75);
  public static final AngularVelocity kFlywheelFarVelocity = RotationsPerSecond.of(65.78);
  public static final AngularVelocity kFlywheelFeedVelocity = RotationsPerSecond.of(50.26);

  // Slot 0 gains from Mirage's ShooterConstants.
  public static final double kFlywheelP = 0.5;
  public static final double kFlywheelI = 0.0;
  public static final double kFlywheelD = 0.0;
  public static final double kFlywheelS = 0.22;
  public static final double kFlywheelV = 0.119;

  public static final Current kFlywheelStatorLimit = Amps.of(100.0);
  public static final Current kFlywheelSupplyLimit = Amps.of(65.0);

  // ---------------------------------------------------------------------------------------------
  // Distance interpolation tables (from Mirage's 0-deg primary shot & feed tables)
  // ---------------------------------------------------------------------------------------------

  /** Distance (m) -> flywheel velocity (RPS) for scoring shots. */
  public static final InterpolatingDoubleTreeMap kShotVelocityTable =
      new InterpolatingDoubleTreeMap();

  /** Distance (m) -> hood position (rotations) for scoring shots. */
  public static final InterpolatingDoubleTreeMap kShotHoodTable =
      new InterpolatingDoubleTreeMap();

  /** Distance (m) -> flywheel velocity (RPS) for feed shots. */
  public static final InterpolatingDoubleTreeMap kFeedVelocityTable =
      new InterpolatingDoubleTreeMap();

  /** Distance (m) -> hood position (rotations) for feed shots. */
  public static final InterpolatingDoubleTreeMap kFeedHoodTable =
      new InterpolatingDoubleTreeMap();

  static {
    double[] shotDistances = {
      1.1142, 1.399, 1.590, 1.810, 2.00, 2.335, 2.610, 3.01, 3.610, 3.980, 4.40, 4.662, 4.96, 6.00
    };
    double[] shotVelocities = {
      42.896, 43.00, 44.36, 44.36, 44.93, 46.06, 46.30, 48.0, 51.7, 52.75, 55.33, 57.90, 59.42,
      65.78
    };
    double[] shotHood = {
      0.0, 0.0, 0.0, 0.14, 0.15, 0.40, 0.76, 0.98, 1.06, 1.40, 1.45, 1.63, 1.70, 2.53
    };
    for (int i = 0; i < shotDistances.length; i++) {
      kShotVelocityTable.put(shotDistances[i], shotVelocities[i]);
      kShotHoodTable.put(shotDistances[i], shotHood[i]);
    }

    double[] feedDistances = {2.803, 3.928, 5.039, 6.187, 6.849, 7.879, 8.739};
    double[] feedVelocities = {28.52, 36.36, 44.02, 50.26, 56.28, 63.77, 67.50};
    double[] feedHood = {3.50, 3.50, 3.50, 3.20, 3.20, 3.60, 3.80};
    for (int i = 0; i < feedDistances.length; i++) {
      kFeedVelocityTable.put(feedDistances[i], feedVelocities[i]);
      kFeedHoodTable.put(feedDistances[i], feedHood[i]);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Simulation model (only used in simulation)
  // ---------------------------------------------------------------------------------------------

  /** Flywheel moment of inertia at the wheel shaft, kg*m^2. */
  public static final double kSimFlywheelMoi = 0.004;

  /** Hood moment of inertia at the motor shaft, kg*m^2. */
  public static final double kSimHoodMoi = 0.0015;

  public static final double kSimHoodLengthMeters = 0.18;
}
