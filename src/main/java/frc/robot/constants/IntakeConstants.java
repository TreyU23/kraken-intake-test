package frc.robot.constants;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;

public final class IntakeConstants {
  public static final CANBus kCANBus = new CANBus(CANPort.CAN_S0);

  public class Arm {
    public static final int kMotorID = 20;

    public static final double kP = 40.0;
    public static final double kI = 0.0;
    public static final double kD = 0.5;
    public static final double kG = 0.26;

    public static final double kStatorLimit = 40.0;
    public static final double kSupplyLimit = 20.0;

    public static final double kForwardLimit = 95.0;
    public static final double kReverseLimit = -5.0;

    public static final double kGearRatio = 25.0;
    public static final double kTolerance = 0.10;
    public static final InvertedValue kInvertedValue = InvertedValue.CounterClockwise_Positive;

    public static final double kStartingPosition = 90.0;
    public static final double kIntakePosition = 0.0;
    public static final double kHomePosition = 45.0;
  }

  public class Roller {
    public static final int kMotorID = 21;

    public static final double kStatorLimit = 120.0;
    public static final double kSupplyLimit = 60.0;

    public static final double kGearRatio = 3.0;
    public static final InvertedValue kInvertedValue = InvertedValue.CounterClockwise_Positive;

    public static final double kIntakeVoltage = 12.0;
  }
}
