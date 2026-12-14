package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceAccessMode;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/**
 * Runs the real Intake commands through the commands v3 scheduler against Phoenix 6 simulated
 * Kraken X60s. Phoenix sim runs in real time, so each loop actually waits 20 ms.
 */
@ResourceLock(value = "SimState", mode = ResourceAccessMode.READ_WRITE)
class IntakeSimTest {
  private static final double kLoopSeconds = 0.02;
  private static final double kPivotToleranceDeg = kPivotTolerance.in(Degrees);

  private static Intake s_intake;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    s_intake = new Intake();
    s_intake.setDefaultCommand(s_intake.idle());

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    // Let the simulated Talons boot and see the enable.
    loopFor(0.25);
  }

  @AfterEach
  void cancelEverything() {
    scheduler().cancelAll();
    loopFor(0.1);
  }

  @Test
  void setPositionCmdReachesTargetAndFinishes() {
    Command command = s_intake.setPositionCmd(kPivotDeployedAngle);
    scheduler().schedule(command);

    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(command), 3.0),
        "setPositionCmd never finished; pivot at " + pivotDeg() + " deg");
    assertEquals(kPivotDeployedAngle.in(Degrees), pivotDeg(), kPivotToleranceDeg);

    // The Talon keeps holding after the command ends.
    loopFor(0.5);
    assertEquals(kPivotDeployedAngle.in(Degrees), pivotDeg(), kPivotToleranceDeg);
  }

  @Test
  void setPositionCmdClampsOutOfRangeTargets() {
    Command forwardCmd = s_intake.setPositionCmd(Degrees.of(400));
    scheduler().schedule(forwardCmd);

    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(forwardCmd), 3.0),
        "clamped forward setPositionCmd never finished; pivot at " + pivotDeg() + " deg");
    assertEquals(kPivotForwardLimit.in(Degrees), pivotDeg(), kPivotToleranceDeg);

    Command reverseCmd = s_intake.setPositionCmd(Degrees.of(-90));
    scheduler().schedule(reverseCmd);

    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(reverseCmd), 3.0),
        "clamped reverse setPositionCmd never finished; pivot at " + pivotDeg() + " deg");
    assertEquals(kPivotReverseLimit.in(Degrees), pivotDeg(), kPivotToleranceDeg);
  }

  @Test
  void holdCurrentPivotAngleTracksMeasuredAngle() {
    Command move = s_intake.setPositionCmd(kPivotMidAngle);
    scheduler().schedule(move);
    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(move), 3.0),
        "move to mid never finished; pivot at " + pivotDeg() + " deg");

    s_intake.holdCurrentPivotAngle();
    assertEquals(pivotDeg(), s_intake.getPivotTarget().in(Degrees), kPivotToleranceDeg);
  }

  @Test
  void idleTakesOverAfterCommandCancels() {
    Command rollerCmd = s_intake.setVoltageCmd(kRollerIntakeVoltage);
    scheduler().schedule(rollerCmd);
    loopFor(0.2);
    assertTrue(scheduler().isRunning(rollerCmd));

    scheduler().cancel(rollerCmd);
    loopFor(0.1);
    assertTrue(
        !s_intake.getRunningCommands().isEmpty()
            && s_intake.getRunningCommands().get(0).name().equals("Intake.Idle"),
        "expected Intake.Idle to take over after cancel");
  }

  @Test
  void setVoltageCmdSpinsRollerUntilCanceledThenStops() {
    Command command = s_intake.setVoltageCmd(kRollerIntakeVoltage);
    scheduler().schedule(command);
    loopFor(0.75);

    assertTrue(scheduler().isRunning(command), "setVoltageCmd should run until canceled");
    assertEquals(kRollerIntakeVoltage.in(Volts), s_intake.getRollerAppliedVolts(), 0.5);
    assertTrue(
        s_intake.getRollerVelocityRps() > 5.0,
        "roller should be spinning forward, was " + s_intake.getRollerVelocityRps() + " rps");

    scheduler().cancel(command);
    loopFor(0.2);
    assertEquals(0.0, s_intake.getRollerAppliedVolts(), 0.1, "roller should stop on cancel");
  }

  @Test
  void setPositionAndVoltageCmdDoesBothAtOnce() {
    Command command =
        s_intake.setPositionAndVoltageCmd(kPivotMidAngle, kRollerIntakeVoltage);
    scheduler().schedule(command);
    loopFor(1.5);

    assertTrue(scheduler().isRunning(command), "combined command should run until canceled");
    assertEquals(kPivotMidAngle.in(Degrees), pivotDeg(), kPivotToleranceDeg);
    assertTrue(s_intake.getRollerVelocityRps() > 5.0, "roller should be spinning");

    scheduler().cancel(command);
    loopFor(0.5);
    assertEquals(0.0, s_intake.getRollerAppliedVolts(), 0.1, "roller should stop on cancel");
    assertEquals(
        kPivotMidAngle.in(Degrees), pivotDeg(), kPivotToleranceDeg, "pivot should keep holding");
  }

  // ---------------------------------------------------------------------------------------------

  private static Scheduler scheduler() {
    return Scheduler.getDefault();
  }

  private static double pivotDeg() {
    return s_intake.getPivotAngle().in(Degrees);
  }

  /** One robot loop: same order as Robot.robotPeriodic, then step the physics. */
  private static void loopOnce() {
    scheduler().run();
    s_intake.periodic();
    s_intake.updateSim(kLoopSeconds);
    Timer.delay(kLoopSeconds);
  }

  private static void loopFor(double seconds) {
    for (int i = 0; i < (int) Math.ceil(seconds / kLoopSeconds); i++) {
      loopOnce();
    }
  }

  private static boolean loopUntil(BooleanSupplier done, double timeoutSeconds) {
    for (int i = 0; i < (int) Math.ceil(timeoutSeconds / kLoopSeconds); i++) {
      loopOnce();
      if (done.getAsBoolean()) {
        return true;
      }
    }
    return false;
  }
}
