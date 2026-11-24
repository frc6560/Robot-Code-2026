package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.scoring.FuelShootCommand;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIOSim;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIOSim;
import org.junit.jupiter.api.Test;

class FuelSimulationSubsystemTest {
    @Test void existingShotCommandFiresActualSimulatedMotorsAndStopsOnRelease() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        SimHooks.pauseTiming();
        SmartDashboard.putBoolean("Fuel/Calibration Mode", true);
        SmartDashboard.putNumber("Fuel/Test Flywheel RPM", 3000);
        SmartDashboard.putNumber("Fuel/Test Tunnel RPM", 1500);
        var io = new ShooterIOSim();
        var shooter = new Shooter(io);
        var indexer = new Indexer(new IndexerIOSim());
        var pose = new Pose2d(2, 1, Rotation2d.kZero);
        var command = new FuelShootCommand(shooter, indexer, () -> pose, ChassisSpeeds::new,
            Commands.none(), () -> true, () -> false, null, "Simulation integration test");
        try (var nt = NetworkTableInstance.create();
                var sim = new FuelSimulation(nt, () -> pose, ChassisSpeeds::new, io::getRPM,
                    indexer::getTunnelRPM, indexer::getTunnelTargetRPM, DriverStation::isEnabled,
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
                "Actual simulated shooter/indexer never fed: " + SmartDashboard.getString("Fuel/Status", ""));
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
            SmartDashboard.putBoolean("Fuel/Calibration Mode", false);
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
            SimHooks.resumeTiming();
        }
    }
}
