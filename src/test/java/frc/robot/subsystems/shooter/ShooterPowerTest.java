package frc.robot.subsystems.shooter;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;

class ShooterPowerTest {
    private final CommandScheduler scheduler = CommandScheduler.getInstance();
    private Shooter shooter;

    @BeforeAll static void initializeHal() {
        assertTrue(HAL.initialize());
        DriverStationBackend.observeUserProgramStarting();
    }

    @BeforeEach void enable() {
        scheduler.cancelAll();
        scheduler.unregisterAllSubsystems();
        scheduler.getDefaultButtonLoop().clear();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach void reset() {
        scheduler.cancelAll();
        scheduler.unregisterAllSubsystems();
        if (shooter != null) shooter.close();
        RoboRioSim.setVInVoltage(12.0);
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    @Test void motorVoltageKeepsShooterAndDriveCommandRunningWithoutControllerVin() {
        // Real IO on the Pi has a Talon voltage measurement but no controller-board VIN reading.
        RoboRioSim.setVInVoltage(Double.NaN);
        var io = new PowerIO(12.0);
        shooter = new Shooter(io);
        shooter.setIdle();
        var drive = new SubsystemBase() {};
        int[] driveExecutions = {0};
        drive.setDefaultCommand(Commands.run(() -> driveExecutions[0]++, drive));

        assertDoesNotThrow(() -> {
            for (int i = 0; i < 5; i++) scheduler.run();
        });
        assertTrue(driveExecutions[0] > 0);
        assertEquals(5, io.outputCalls);
        assertTrue(Double.isFinite(io.velocity));
        assertTrue(Double.isFinite(io.feedforward));
        assertTrue(shooter.getSetpointRPM() > 0);
    }

    @Test void invalidMotorVoltageDoesNotCreateNonfiniteOutputs() {
        var io = new PowerIO(Double.NaN);
        shooter = new Shooter(io);
        shooter.setGoal(3000);
        assertDoesNotThrow(shooter::periodic);
        assertEquals(0, shooter.getSetpointRPM());
        assertTrue(Double.isFinite(io.velocity));
        assertTrue(Double.isFinite(io.feedforward));
    }

    private static class PowerIO implements ShooterIO {
        private final double voltage;
        private double velocity;
        private double feedforward;
        private int outputCalls;

        PowerIO(double voltage) { this.voltage = voltage; }
        @Override public void updateInputs(ShooterIOInputs inputs) {
            inputs.leaderConnected = true;
            inputs.followerConnected = true;
            inputs.supplyVoltage = voltage;
        }
        @Override public void applyOutputs(ShooterIOOutputs outputs) {
            velocity = outputs.velocityRadsPerSec;
            feedforward = outputs.feedforwardVolts;
            outputCalls++;
        }
    }
}
