package frc.robot.subsystems.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import frc.robot.Constants.ShooterConstants;

class ShooterTest {
    /** About a 15 ft hub shot. */
    private static final double SHOT_RPM = 3000.0;

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
    }

    @BeforeEach
    void enable() {
        RoboRioSim.setVInVoltage(12.0);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void reset() {
        RoboRioSim.setVInVoltage(12.0);
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    private static void step(Shooter shooter, int cycles) {
        for (int i = 0; i < cycles; i++) {
            shooter.periodic();
        }
    }

    @Test void launchedBallRemovesEnergyFromActualFlywheelAndControllerRecovers() {
        var io = new ShooterIOSim();
        var shooter = new Shooter(io);
        shooter.setGoal(SHOT_RPM);
        step(shooter, 250);
        double before = io.getRPM();
        io.removeEnergy(8.0);
        double after = io.getRPM();
        assertTrue(after < before - 10);
        double radiansPerRPM = 2 * Math.PI / 60;
        assertEquals(8.0, 0.5 * ShooterConstants.FLYWHEEL_MOI * radiansPerRPM * radiansPerRPM
            * (before*before - after*after), 1e-9);
        step(shooter, 150);
        assertTrue(shooter.withinTolerance(ShooterConstants.FLYWHEEL_RPM_TOLERANCE));
    }

    @Test
    void setpointIsRateLimitedAndMeasuredSpeedFollowsIt() {
        Shooter shooter = new Shooter(new ShooterIOSim());
        shooter.setGoal(SHOT_RPM);

        step(shooter, 1);
        assertTrue(shooter.getSetpointRPM() < SHOT_RPM, "setpoint should ramp, not jump");
        assertFalse(shooter.atTarget());

        int cycles = 0;
        while (!shooter.atTarget() && cycles < 500) {
            step(shooter, 1);
            cycles++;
            assertTrue(shooter.getSetpointRPM() <= SHOT_RPM + 1e-6);
        }
        assertTrue(shooter.atTarget(), "setpoint never reached the goal");
        assertTrue(cycles > 5, "spin-up from rest can't be near-instant at this inertia");

        step(shooter, 50);
        assertTrue(
            shooter.withinTolerance(ShooterConstants.FLYWHEEL_RPM_TOLERANCE),
            "measured " + shooter.getCurrentRPM() + " RPM vs goal " + SHOT_RPM);
    }

    @Test
    void bangBangReachesGoal() {
        Shooter shooter = new Shooter(new ShooterIOSim());
        shooter.setGoal(SHOT_RPM, true);
        step(shooter, 250);

        assertTrue(shooter.atTarget());
        assertTrue(
            shooter.withinTolerance(ShooterConstants.FLYWHEEL_RPM_TOLERANCE),
            "measured " + shooter.getCurrentRPM() + " RPM vs goal " + SHOT_RPM);
    }

    @Test
    void teleopIdleHoldsOneThousandAndNeverReady() {
        Shooter shooter = new Shooter(new ShooterIOSim());
        shooter.setIdle();
        step(shooter, 150);

        assertFalse(shooter.atTarget());
        assertEquals(1000.0, shooter.getGoalRPM(), 1.0);
        assertEquals(1000.0, shooter.getCurrentRPM(), 150.0);
    }

    @Test void idleZoneGateStopsExistingIdleButAllowsExplicitShootingGoals() {
        boolean[] ownZone = {true};
        Shooter shooter = new Shooter(new ShooterIOSim(), () -> ownZone[0]);
        shooter.setIdle();
        step(shooter, 20);
        assertEquals(1000, shooter.getGoalRPM(), 1e-6);
        ownZone[0] = false;
        step(shooter, 1);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        shooter.setIdle();
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        shooter.setGoal(SHOT_RPM);
        step(shooter, 1);
        assertEquals(SHOT_RPM, shooter.getGoalRPM(), 1e-6);
        ownZone[0] = true;
        shooter.setIdle();
        assertEquals(1000, shooter.getGoalRPM(), 1e-6);
    }

    @Test
    void returnsToIdleAfterShotEvenWhenBatterySags() {
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        Shooter shooter = new Shooter(new ShooterIOSim());
        shooter.setGoal(SHOT_RPM);
        step(shooter, 150);
        assertEquals(SHOT_RPM, shooter.getSetpointRPM(), 1.0);

        // Below the shot-speed back-EMF: no positive acceleration is available,
        // but that must not freeze the downward ramp when the bumper is released.
        RoboRioSim.setVInVoltage(8.0);
        shooter.setIdle();
        step(shooter, 1);
        assertTrue(shooter.getSetpointRPM() < SHOT_RPM);
        step(shooter, 150);
        assertEquals(ShooterConstants.FLYWHEEL_IDLE_RPM, shooter.getSetpointRPM(), 1.0);
        assertEquals(ShooterConstants.FLYWHEEL_IDLE_RPM, shooter.getCurrentRPM(), 150.0);
        assertFalse(shooter.atTarget());
    }

    @Test
    void stopReseedsSetpointFromMeasuredSpeed() {
        Shooter shooter = new Shooter(new ShooterIOSim());
        shooter.setGoal(SHOT_RPM);
        step(shooter, 150);

        shooter.stop();
        step(shooter, 1);
        assertFalse(shooter.atTarget());
        assertEquals(shooter.getCurrentRPM(), shooter.getSetpointRPM(), 50.0);
    }

    @Test
    void disabledCoastsRegardlessOfGoal() {
        Shooter shooter = new Shooter(new ShooterIOSim());
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();

        shooter.setGoal(SHOT_RPM);
        step(shooter, 50);

        assertFalse(shooter.atTarget());
        assertEquals(0.0, shooter.getCurrentRPM(), 1.0);
    }
}
