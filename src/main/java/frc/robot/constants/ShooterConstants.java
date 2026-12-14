package frc.robot.constants;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;

public final class ShooterConstants {
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  public class Hood {
    public static final int kMotorID = 14;

    public static final double kP = 13.0;
    public static final double kI = 0.0;
    public static final double kD = 0.8;
    public static final double kS = 0.25;

    public static final double kStatorLimit = 40.0;
    public static final double kSupplyLimit = 15.0;

    public static final double kForwardLimit = 4.30;
    public static final double kReverseLimit = 0.0;

    public static final double kTolerance = 0.08;
    public static final InvertedValue kInvertedValue = InvertedValue.CounterClockwise_Positive;
  }

  public class Roller {
    public static final int kMotorID = 15;

    public static final double kStatorLimit = 100.0;
    public static final double kSupplyLimit = 65.0;

    public static final double kP = 0.5;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kV = 0.119;
    public static final double kS = 0.22;

    public static final InvertedValue kInvertedValue = InvertedValue.CounterClockwise_Positive;
  }
}
