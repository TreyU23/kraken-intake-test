package frc.robot.mechanisms;

import static frc.robot.constants.TurretConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;

import java.util.OptionalDouble;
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
 * Unit tests for Mirage's turret math (wrapping, nearest-branch selection, backlash compensation,
 * CRT solving) plus Commands v3 simulation tests against Phoenix 6 simulated Kraken X60 + CANcoders.
 */
@ResourceLock(value = "SimState", mode = ResourceAccessMode.READ_WRITE)
class TurretSimTest {
  private static final double kLoopSeconds = 0.02;
  private static final double kTolDeg = kTolerance.in(Degrees);

  private static Turret s_turret;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    s_turret = new Turret();
    s_turret.setDefaultCommand(s_turret.idle());

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    loopFor(0.25);
  }

  @AfterEach
  void cancelEverything() {
    scheduler().cancelAll();
    loopFor(0.1);
  }

  @Test
  void wrapAngleNormalizesIntoHalfOpenRange() {
    assertEquals(0.0, Turret.wrapAngle(0.0), 1e-9);
    assertEquals(-0.5, Turret.wrapAngle(0.5), 1e-9);
    assertEquals(0.25, Turret.wrapAngle(1.25), 1e-9);
    assertEquals(-0.25, Turret.wrapAngle(-1.25), 1e-9);
  }

  @Test
  void selectSetpointPicksNearestReachableBranch() {
    // Mirage Left Turret limits: [-0.725, 0.475].
    // Target +0.35 has equivalent -0.65 inside limits; from lastSetpoint = -0.60, pick -0.65.
    var sel = Turret.selectSetpoint(0.35, -0.60, -0.725, 0.475);
    assertTrue(sel.reachable());
    assertEquals(-0.65, sel.setpointRotations(), 1e-9);

    // From lastSetpoint = 0.20, pick +0.35.
    var selPos = Turret.selectSetpoint(0.35, 0.20, -0.725, 0.475);
    assertTrue(selPos.reachable());
    assertEquals(0.35, selPos.setpointRotations(), 1e-9);

    // Unreachable arc when limits are narrower than 1 rotation.
    var unreachable = Turret.selectSetpoint(0.45, 0.0, -0.25, 0.25);
    assertFalse(unreachable.reachable());
    assertEquals(0.0, unreachable.setpointRotations(), 1e-9);
  }

  @Test
  void backlashOffsetRampsThroughNeutralAndSaturates() {
    assertEquals(0.0, Turret.backlashOffset(kChainNeutralRotations), 1e-9);
    assertEquals(
        kBacklashCompRotations,
        Turret.backlashOffset(kChainNeutralRotations + kBacklashBandRotations * 2.0),
        1e-9);
    assertEquals(
        -kBacklashCompRotations,
        Turret.backlashOffset(kChainNeutralRotations - kBacklashBandRotations * 2.0),
        1e-9);
    assertEquals(
        kBacklashCompRotations * 0.5,
        Turret.backlashOffset(kChainNeutralRotations + kBacklashBandRotations * 0.5),
        1e-9);
  }

  @Test
  void solveCRTRecoversTrueTurretAngle() {
    double[] trueAngles = {-0.60, -0.25, 0.0, 0.18, 0.42};
    for (double expected : trueAngles) {
      double enc10 = expected * k10TEncoderRatio;
      double enc11 = expected * k11TEncoderRatio;
      OptionalDouble solved = Turret.solveCRT(enc10, enc11);
      assertTrue(solved.isPresent(), "CRT failed to solve for " + expected);
      assertEquals(expected, solved.getAsDouble(), 1e-4);
    }
  }

  @Test
  void setAngleCmdReachesTargetAndHolds() {
    Command move = s_turret.setAngleCmd(Degrees.of(90.0));
    scheduler().schedule(move);

    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(move), 3.0),
        "setAngleCmd never finished; turret at " + turretDeg() + " deg");
    assertEquals(90.0, turretDeg(), kTolDeg);

    loopFor(0.4);
    assertEquals(90.0, turretDeg(), kTolDeg);
  }

  @Test
  void setMotorRotationCmdClampsToSoftLimits() {
    Command movePastMax = s_turret.setMotorRotationCmd(Rotations.of(2.0));
    scheduler().schedule(movePastMax);

    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(movePastMax), 3.0),
        "clamped setMotorRotationCmd never finished; turret at " + turretDeg() + " deg");
    assertEquals(kMaxAngle.in(Degrees), turretDeg(), kTolDeg);
  }

  private static Scheduler scheduler() {
    return Scheduler.getDefault();
  }

  private static double turretDeg() {
    return s_turret.getAngle().in(Degrees);
  }

  private static void loopOnce() {
    scheduler().run();
    s_turret.periodic();
    s_turret.updateSim(kLoopSeconds);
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
