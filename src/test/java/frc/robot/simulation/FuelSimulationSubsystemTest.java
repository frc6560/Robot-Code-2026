package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.Commands;
import frc.robot.commands.scoring.FuelShootCommand;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIOSim;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIOSim;
import org.junit.jupiter.api.Test;

class FuelSimulationSubsystemTest {
    @Test void existingShotCommandFiresActualSimulatedMotorsAndStopsOnRelease() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        SimHooks.pauseTiming();
        Dashboard.putBoolean("Fuel/Calibration Mode", true);
        Dashboard.putNumber("Fuel/Test Flywheel RPM", 3000);
        Dashboard.putNumber("Fuel/Test Tunnel RPM", 1500);
        var io = new ShooterIOSim();
        var shooter = new Shooter(io);
        var indexer = new Indexer(new IndexerIOSim());
        var pose = new Pose2d(2, 1, Rotation2d.ZERO);
        var command = new FuelShootCommand(shooter, indexer, () -> pose, ChassisVelocities::new,
            Commands.none(), () -> true, () -> false, null, "Simulation integration test");
        try (var nt = NetworkTableInstance.create();
                var sim = new FuelSimulation(nt, () -> pose, ChassisVelocities::new, io::getRPM,
                    indexer::getTunnelRPM, indexer::getTunnelTargetRPM, RobotState::isEnabled,
                    io::removeEnergy)) {
            command.initialize();
            for (int i = 0; i < 400; i++) {
                shooter.periodic();
                indexer.periodic();
                command.execute();
                sim.update(0.02);
                SimHooks.stepTiming(0.02);
            }
            assertTrue(sim.physics().launched() > 10,
                "Actual simulated shooter/indexer never fed: " + Dashboard.getString("Fuel/Status", ""));
            assertTrue(sim.physics().poses().length > 0);
            command.end(false);
            long count = sim.physics().launched();
            for (int i = 0; i < 50; i++) {
                shooter.periodic();
                indexer.periodic();
                sim.update(0.02);
                SimHooks.stepTiming(0.02);
            }
            assertEquals(count, sim.physics().launched());
        } finally {
            command.end(true);
            Dashboard.putBoolean("Fuel/Calibration Mode", false);
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
            SimHooks.resumeTiming();
        }
    }
}
