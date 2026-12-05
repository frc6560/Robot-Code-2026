package frc.robot.commands.scoring;

import static org.junit.jupiter.api.Assertions.*;

import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Constants;
import frc.robot.autonomous.AutoCommands;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.indexer.*;
import frc.robot.subsystems.shooter.*;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.utility.shooting.*;
import java.io.File;
import org.junit.jupiter.api.*;

class BackUpAndShootCommandTest {
    static SwerveSubsystem drive;
    Shooter shooter;
    Indexer indexer;
    Intake intake;
    Path plannedPath;
    BackUpAndShootCommand command;
    boolean pit;
    boolean indexerReady;

    @BeforeAll static void initialize() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
        drive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/falcon"));
    }

    @BeforeEach void setup() {
        SimHooks.pauseTiming();
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Dashboard.putNumber(LaunchSpeedTuning.REQUEST_KEY, 1.0);
        // These dashboard settings must never bypass the autonomous trajectory checks.
        Dashboard.putBoolean("Fuel/Calibration Mode", true);
        shooter = new Shooter(new ShooterIO() {}) {
            @Override public boolean atTarget() { return true; }
            @Override public boolean isHardwareReady() { return true; }
            @Override public double getCurrentRPM() { return getGoalRPM(); }
        };
        indexerReady = true;
        indexer = new Indexer(new IndexerIO() {}) {
            @Override public boolean isTunnelReady() { return indexerReady; }
        };
        intake = new Intake(new IntakeIO() {});
        var factory = new AutoCommands(drive, intake, shooter);
        command = new BackUpAndShootCommand(drive, shooter, indexer,
            new FuelShotModel(LaunchCalibration.ideal()), () -> pit, "Ideal", path -> {
                plannedPath = path;
                return factory.followFieldPath(path);
            });
    }

    void pose(double range) {
        drive.resetOdometry(new Pose2d(Constants.FieldConstants.BLUE_HUB_CENTER.getX() - range,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(), new Rotation2d()));
    }

    void cycles(int count) {
        for (int i = 0; i < count && !command.isFinished(); i++) {
            SimHooks.stepTiming(0.02);
            command.execute();
        }
    }

    String phase() { return Dashboard.getString("Auto/Back Up and Shoot/Phase", ""); }

    @Test void bLineRetreatsExactlyTwoMetersBeforeUnloadingAndCanBeReused() {
        pose(0.8);
        command.initialize();
        cycles(20);
        assertEquals("RETREAT", phase());
        assertNotNull(plannedPath);
        assertFalse(((Path.Waypoint) plannedPath.getElement(0)).rotationTarget().profiledRotation());
        assertFalse(((Path.Waypoint) plannedPath.getElement(1)).rotationTarget().profiledRotation());
        assertEquals(1.0, plannedPath.getPathConstraints().getMaxVelocityMetersPerSec().get().get(0).value());
        assertEquals(0.75, plannedPath.getPathConstraints().getMaxAccelerationMetersPerSec2().get().get(0).value());
        assertEquals(0, indexer.getTunnelTargetRPM());
        // A reachable shot before reaching the fixed endpoint must still not feed.
        pose(1.5);
        cycles(30);
        assertEquals("RETREAT", phase());
        assertEquals(0, indexer.getTunnelTargetRPM());
        Pose2d end = new Pose2d(plannedPath.getTranslations().get(1), new Rotation2d());
        assertEquals(2.0, end.getTranslation().getDistance(plannedPath.getTranslations().get(0)), 1e-9);
        drive.resetOdometry(end);
        cycles(100);
        assertEquals("SHOOT", phase());
        assertTrue(indexer.getTunnelTargetRPM() > 0);
        cycles(350);
        assertEquals("DONE", phase());
        assertTrue(command.isFinished());
        assertEquals(0, shooter.getGoalRPM());
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        command.end(false);
        pose(0.8);
        command.initialize();
        assertFalse(command.isFinished());
        cycles(20);
        command.end(true);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, shooter.getGoalRPM());
    }

    @Test void plannerUsesFixedDistanceOnBothAlliancesWithoutFieldRejection() {
        var model = new FuelShotModel(LaunchCalibration.ideal());
        for (var alliance : Alliance.values()) {
            boolean blue = alliance == Alliance.BLUE;
            var hub = blue ? Constants.FieldConstants.BLUE_HUB_CENTER : Constants.FieldConstants.RED_HUB_CENTER;
            var start = new Pose2d(hub.getX() + (blue ? -0.8 : 0.8), hub.getY(), new Rotation2d());
            var end = BackUpAndShootCommand.findRetreatEnd(start, alliance);
            assertNotNull(end);
            assertEquals(2.0, end.getTranslation().getDistance(start.getTranslation()), 1e-9);
            assertTrue(model.solve(FuelShootCommand.releasePosition(end).getDistance(hub)).valid());
        }
        var tooCloseToWall = new Pose2d(1.0, 4.03, new Rotation2d());
        var beyondWall = BackUpAndShootCommand.findRetreatEnd(tooCloseToWall, Alliance.BLUE);
        assertNotNull(beyondWall);
        assertEquals(-1.0, beyondWall.getX(), 1e-9);
    }

    @Test void leftStartInitializesFollowerEvenWhenEndpointIsOutsideField() {
        var source = new Path("non-human");
        var start = (Path.Waypoint) source.getElement(0);
        drive.resetOdometry(new Pose2d(start.translationTarget().translation(), start.rotationTarget().rotation()));
        command.initialize();
        cycles(1);
        assertFalse(command.isFinished());
        assertEquals("RETREAT", phase());
        assertNotNull(plannedPath);
        assertEquals("", Dashboard.getString("Auto/Back Up and Shoot/Abort Reason", ""));
        assertEquals(start.translationTarget().translation().getX() - 2, plannedPath.getTranslations().get(1).getX(), 1e-6);
        assertEquals(start.translationTarget().translation().getY(), plannedPath.getTranslations().get(1).getY(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
    }

    @Test void unknownAllianceAbortsAndDisableAndPitStillStop() {
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.notifyNewData();
        drive.resetOdometry(new Pose2d(-1, -1, new Rotation2d()));
        command.initialize(); cycles(1);
        assertEquals("ABORTED", phase());
        command.end(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        pose(0.8);
        command.initialize(); pit = true; cycles(1);
        assertEquals("ABORTED", phase());
        assertEquals(0, shooter.getGoalRPM());
        pit = false;
        command.initialize();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData(); cycles(1);
        assertEquals("ABORTED", phase());
        assertEquals(0, indexer.getTunnelTargetRPM());
    }

    @Test void retreatKeepsYAndHeadingOnBothAlliances() {
        for (var alliance : Alliance.values()) {
            var pose = new Pose2d(8, 2, Rotation2d.fromDegrees(73));
            var end = BackUpAndShootCommand.findRetreatEnd(pose, alliance);
            assertEquals(pose.getX() + (alliance == Alliance.BLUE ? -2 : 2), end.getX(), 1e-9);
            assertEquals(pose.getY(), end.getY(), 1e-9);
            assertEquals(pose.getRotation(), end.getRotation());
        }
    }

    @AfterEach void cleanup() {
        command.end(true);
        CommandScheduler.getInstance().unregisterSubsystem(shooter, indexer, intake);
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    @AfterAll static void cleanupDrive() { CommandScheduler.getInstance().unregisterSubsystem(drive); }
}
