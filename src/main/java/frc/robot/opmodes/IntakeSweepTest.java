package frc.robot.opmodes;

import static frc.robot.constants.IntakeConstants.*;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.mechanisms.Intake;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * Hands-free run through all three intake commands, for watching in simulation or on the bench
 * without a gamepad. Starts as soon as the robot is enabled in this opmode.
 */
@Autonomous(name = "Intake Sweep Test", description = "Runs every intake command in sequence")
public class IntakeSweepTest implements OpMode {
  private final Trigger m_enabled = new Trigger(RobotState::isEnabled);

  public IntakeSweepTest(Robot robot) {
    m_enabled.onTrue(sweep(robot.getRobotContainer().getIntake()));
  }

  private static Command sweep(Intake intake) {
    return Command.noRequirements(
            coroutine -> {
              // setPositionCmd finishes on its own once the pivot arrives.
              coroutine.await(intake.setPositionCmd(kPivotDeployedAngle));

              // setVoltageCmd runs until canceled, so give each one a time limit.
              coroutine.await(
                  intake.setVoltageCmd(kRollerIntakeVoltage).withTimeout(Seconds.of(1.5)));
              coroutine.await(
                  intake.setVoltageCmd(kRollerEjectVoltage).withTimeout(Seconds.of(0.75)));

              coroutine.await(intake.setPositionCmd(kPivotStowedAngle));
              coroutine.wait(Seconds.of(0.5));

              // Both at once: pivot to mid while the roller runs.
              coroutine.await(
                  intake
                      .setPositionAndVoltageCmd(kPivotMidAngle, kRollerIntakeVoltage)
                      .withTimeout(Seconds.of(2.0)));

              coroutine.await(intake.setPositionCmd(kPivotStowedAngle));
            })
        .named("Intake Sweep Test");
  }
}
