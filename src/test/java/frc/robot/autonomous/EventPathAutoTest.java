package frc.robot.autonomous;

import static org.junit.jupiter.api.Assertions.*;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Filesystem;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.commands.scoring.FuelShootCommand;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.indexer.*;
import frc.robot.subsystems.intake.*;
import frc.robot.subsystems.shooter.*;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.utility.shooting.*;
import java.io.File;
import org.junit.jupiter.api.*;

class EventPathAutoTest {
    static SwerveSubsystem drive;
    Shooter shooter;
    Indexer indexer;
    Intake intake;
    AutoCommands factory;
    FuelShotModel model;
    Command auto;
    double roller, extension;
    @BeforeAll static void hal() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
        drive = frc.robot.TestDrivetrain.get();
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
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        shooter = new Shooter(new ShooterIO() {}) {
            @Override public boolean atTarget() { return getGoalRPM() > 1000; }
            @Override public boolean isHardwareReady() { return true; }
            @Override public double getCurrentRPM() { return getGoalRPM(); }
        };
        indexer = new Indexer(new IndexerIO() {}) {
            @Override public boolean isTunnelReady() { return true; }
        };
        intake = new Intake(new IntakeIO() {
            @Override public void updateInputs(IntakeIOInputs input) {
                input.configured = input.deployConnected = input.deployHomed = true;
                input.rollerConnected = input.rollerConfigured = true;
                input.deployPositionRotations = extension;
            }
            @Override public void setRollerRPM(double rpm) { roller = rpm; }
        });
        model = new FuelShotModel(LaunchCalibration.ideal());
        factory = new AutoCommands(drive, intake, shooter);
    }
    void cycles(int count) {
        for (int i = 0; i < count; i++) {
            auto.execute();
            intake.periodic();
            SimHooks.stepTiming(0.02);
        }
    }
    @Test void revDoesNotFeedAndFinalShotMatchesTeleopAndPersistsUntilAutoEnds() {
        var path = new Path("hub");
        auto = factory.getCompetitionAuto("hub", false, indexer, () -> false, model, "Ideal");
        auto.initialize();
        cycles(1);
        assertEquals(1000, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
        var start = path.getTranslations().get(0);
        var end = path.getTranslations().get(1);
        drive.resetOdometry(new Pose2d(start.interpolate(end, 0.6), new org.wpilib.math.geometry.Rotation2d()));
        cycles(5);
        assertTrue(shooter.getGoalRPM() > 1000);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        drive.resetOdometry(new Pose2d(end, new org.wpilib.math.geometry.Rotation2d()));
        cycles(30);
        double rpm = shooter.getGoalRPM();
        double tunnel = indexer.getTunnelTargetRPM();
        double floor = indexer.getFloorTargetRPM();
        assertTrue(tunnel > 0 && floor > 0);
        cycles(350);
        assertFalse(auto.isFinished()); // No six-second cutoff on the primary path autos.
        assertEquals(tunnel, indexer.getTunnelTargetRPM());
        auto.end(true);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(1000, shooter.getGoalRPM(), 1e-6);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
        var teleop = FuelShootCommand.aimedShot(drive, shooter, indexer, ChassisVelocities::new,
            () -> false, model, "Ideal", false);
        teleop.initialize();
        for (int i = 0; i < 30; i++) { teleop.execute(); SimHooks.stepTiming(0.02); }
        assertEquals(rpm, shooter.getGoalRPM(), 1e-6);
        assertEquals(tunnel, indexer.getTunnelTargetRPM());
        assertEquals(floor, indexer.getFloorTargetRPM());
        teleop.end(true);
    }
    @Test void intakeEventRunsRollersWithoutEncoderExtensionAndCancellationClearsIt() {
        auto = factory.getCompetitionAuto("non-human", false, indexer, () -> false, model, "Ideal");
        var path = new Path("non-human");
        auto.initialize();
        var start = path.getTranslations().get(0);
        var next = path.getTranslations().get(1);
        drive.resetOdometry(new Pose2d(start.interpolate(next, 0.3), new org.wpilib.math.geometry.Rotation2d(Math.PI)));
        extension = 0.0; // No encoder-extension gate, including in autonomous.
        cycles(10);
        assertEquals(frc.robot.Constants.IntakeConstants.ROLLER_RPM, roller);
        cycles(20);
        assertEquals(frc.robot.Constants.IntakeConstants.ROLLER_RPM, roller);
        auto.end(true);
        intake.periodic();
        assertEquals(0, roller);
    }
    @Test void allThreePathsLoadAndUseRegisteredEventNames() {
        for (String name : new String[] {"hub", "human", "non-human"}) {
            var path = new Path(name);
            assertTrue(path.isValid());
            assertTrue(path.getPathElements().stream().anyMatch(
                e -> e instanceof Path.EventTrigger event && event.libKey().equals("rev")));
            assertTrue(path.getPathElements().stream().anyMatch(
                e -> e instanceof Path.EventTrigger event && event.libKey().equals("shoot")));
        }
    }
    @Test void redChoiceResetsToRotatedPoseAndNeverFlipsAgainOnRestart() {
        DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
        DriverStationSim.notifyNewData();
        auto = factory.getCompetitionAuto("hub", true, indexer, () -> false, model, "Ideal");
        var red = AutoCommands.competitionPath("hub", true);
        var start = (Path.Waypoint) red.getElement(0);
        var end = (Path.Waypoint) red.getElement(red.getPathElements().size() - 1);
        for (int run = 0; run < 2; run++) {
            auto.initialize();
            assertEquals(start.translationTarget().translation().getX(), drive.getPose().getX(), 1e-6);
            assertEquals(start.translationTarget().translation().getY(), drive.getPose().getY(), 1e-6);
            assertEquals(0, org.wpilib.math.util.MathUtil.angleModulus(
                drive.getPose().getRotation().minus(start.rotationTarget().rotation()).getRadians()), 1e-6);
            drive.resetOdometry(new Pose2d(end.translationTarget().translation(), end.rotationTarget().rotation()));
            cycles(30);
            assertTrue(indexer.getTunnelTargetRPM() > 0);
            auto.end(true);
        }
    }

    @Test void chooserExposesAllSixAllianceAndPositionChoices() {
        var selections = new java.util.HashSet<String>();
        var chooser = new AutoModeChooser(factory, (name, red) -> {
            selections.add(name + ":" + red);
            return factory.getCompetitionAuto(name, red, indexer, () -> false, model, "Ideal");
        }, org.wpilib.command2.Commands.none());
        assertEquals(java.util.Set.of("hub:false", "hub:true", "human:false", "human:true",
            "non-human:false", "non-human:true"), selections);
        // WPILib 2027 publishes choosers as tunables; unit tests have no dashboard backend, so read
        // the published options through WPILib's mock backend.
        var backend = new org.wpilib.tunable.MockTunableBackend();
        org.wpilib.tunable.TunableRegistry.registerBackend("/TestChooser", backend);
        org.wpilib.tunable.Tunables.publish("/TestChooser/CompetitionChooser", chooser.getAutoChooser());
        String[] options = backend.getValue("/TestChooser/CompetitionChooser/options", String[].class);
        assertTrue(java.util.Arrays.asList(options).containsAll(java.util.List.of(
            "Blue Left", "Blue Center", "Blue Right", "Red Left", "Red Center", "Red Right")));
        assertEquals("Blue Center", chooser.getAutoChooser().getSelected().getName());
    }

    @AfterEach void cleanup() {
        if (auto != null) auto.end(true);
        CommandScheduler.getInstance().unregisterSubsystem(shooter, indexer, intake);
        DriverStationSim.resetData(); DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }
    @AfterAll static void cleanupDrive() { CommandScheduler.getInstance().unregisterSubsystem(drive); }
}
