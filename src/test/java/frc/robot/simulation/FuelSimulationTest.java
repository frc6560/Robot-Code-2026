package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTableInstance;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class FuelSimulationTest {
    @BeforeAll static void hal() { assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting(); }

    @Test void actualFeederGatesLaunchAndPublishesPoseArrayWithUnlimitedPreload() {
        double[] rpm = {3000, 0, 0}, energy = {0};
        boolean[] enabled = {true};
        try (var nt = NetworkTableInstance.create();
                var subscriber = nt.getStructArrayTopic("/SmartDashboard/Sim/Fuel/Balls", Pose3d.struct)
                    .subscribe(new Pose3d[0]);
                var sim = new FuelSimulation(nt, () -> new Pose2d(7, 1, Rotation2d.ZERO),
                    ChassisVelocities::new, () -> rpm[0], () -> rpm[1], () -> rpm[2], () -> enabled[0],
                    joules -> energy[0] += joules)) {
            for (int i = 0; i < 50; i++) sim.update(0.02);
            assertEquals(0, sim.physics().launched());
            rpm[1] = rpm[2] = 1500;
            for (int i = 0; i < 50; i++) sim.update(0.02);
            assertTrue(sim.physics().launched() >= 7);
            assertTrue(energy[0] > 0);
            assertTrue(subscriber.get().length > 0, "AdvantageScope must receive typed Pose3d[]");
            var published = subscriber.get()[0];
            assertTrue(published.getZ() > 0);
            long count = sim.physics().launched();
            rpm[2] = 0; // Residual tunnel speed after releasing the control must not keep feeding.
            for (int i = 0; i < 50; i++) sim.update(0.02);
            assertEquals(count, sim.physics().launched());
            rpm[2] = 1500;
            enabled[0] = false;
            for (int i = 0; i < 50; i++) sim.update(0.02);
            assertEquals(count, sim.physics().launched());
            enabled[0] = true;
            rpm[1] = -1500;
            for (int i = 0; i < 50; i++) sim.update(0.02);
            assertEquals(count, sim.physics().launched());
            rpm[1] = 1500;
            for (int i = 0; i < 1000; i++) sim.update(0.02);
            assertTrue(sim.physics().launched() > 100, "Preload must not run out at a hopper count");
        }
    }

    @Test void chassisTranslationAndAngularVelocityAreIncludedAtRelease() {
        var velocity = FuelSimulation.releaseVelocity(new Pose2d(0, 0, Rotation2d.fromDegrees(90)),
            new ChassisVelocities(2, 3, 4), 0.5, 0.25);
        assertEquals(-5, velocity.getX(), 1e-9);
        assertEquals(1, velocity.getY(), 1e-9);
    }
}
