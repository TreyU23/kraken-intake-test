package frc.robot.constants;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;

public final class TurretConstants {
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  public static final int kMotorID = 22;

  public static final double kGearRatio = 5.75 * 44.0 / 12.0;

  public static final double kP = 100.0;
  public static final double kI = 0.0;
  public static final double kD = 0.0;
  public static final double kS = 0.5;
  public static final double kV = 0.12 * kGearRatio;
  public static final double kOmegaFeedForwardGain = 1.1;

  public static final double kPeakForwardVolts = 4.0;
  public static final double kPeakReverseVolts = -4.0;

  public static final double kStatorLimit = 30.0;
  public static final double kSupplyLimit = 15.0;

  public static final double kForwardLimit = 0.475;
  public static final double kReverseLimit = -0.725;
  public static final double kStartingPosition = 0.0;

  public static final double kTolerance = 0.04;
  public static final InvertedValue kInvertedValue = InvertedValue.CounterClockwise_Positive;

  public static final double kOffset = 0.003;
  public static final double kChainNeutral = -0.13;
  public static final double kBacklashComp = 0.008;
  public static final double kBacklashBand = 0.015;

  public class CANCoder {
    public static final int k10TID = 26;
    public static final int k11TID = 27;

    public static final double k10TRatio = 5.75;
    public static final double k11TRatio = 5.75 * 10.0 / 11.0;

    public static final double k10TMagnetOffset = -0.739990234375;
    public static final double k11TMagnetOffset = -0.5087890625;

    public static final double kCRTMinRange = -0.8;
    public static final double kCRTMaxRange = 0.8;
    public static final double kCRTMatchTolerance = 0.05;
  }
}
