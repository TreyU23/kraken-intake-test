package frc.robot.opmodes;

import static frc.robot.constants.IntakeConstants.*;

import frc.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/**
 * Gamepad-driven test of every intake command. Bindings made here only exist while this opmode
 * is selected.
 *
 * <table>
 *   <caption>Bindings</caption>
 *   <tr><td>A (face down)</td><td>setPositionCmd: deploy (0 deg)</td></tr>
 *   <tr><td>B (face right)</td><td>setPositionCmd: mid (45 deg)</td></tr>
 *   <tr><td>Y (face up)</td><td>setPositionCmd: stow (90 deg)</td></tr>
 *   <tr><td>Right bumper (hold)</td><td>setVoltageCmd: intake</td></tr>
 *   <tr><td>Left bumper (hold)</td><td>setVoltageCmd: eject</td></tr>
 *   <tr><td>Right trigger (hold)</td><td>setPositionAndVoltageCmd: deploy + intake</td></tr>
 * </table>
 */
@Teleop(name = "Intake Bench Test", description = "Gamepad test of all intake commands")
public class IntakeBenchTest implements OpMode {
  public IntakeBenchTest(Robot robot) {
    var container = robot.getRobotContainer();
    var intake = container.getIntake();
    var pad = container.getDriverController();

    pad.faceDown().onTrue(intake.setPositionCmd(kPivotDeployedAngle));
    pad.faceRight().onTrue(intake.setPositionCmd(kPivotMidAngle));
    pad.faceUp().onTrue(intake.setPositionCmd(kPivotStowedAngle));

    pad.rightBumper().whileTrue(intake.setVoltageCmd(kRollerIntakeVoltage));
    pad.leftBumper().whileTrue(intake.setVoltageCmd(kRollerEjectVoltage));

    pad.rightTrigger()
        .whileTrue(intake.setPositionAndVoltageCmd(kPivotDeployedAngle, kRollerIntakeVoltage));
  }
}
