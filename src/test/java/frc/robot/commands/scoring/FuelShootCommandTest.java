package frc.robot.commands.scoring;

import static org.junit.jupiter.api.Assertions.*;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Constants;
import frc.robot.subsystems.indexer.*;
import frc.robot.subsystems.shooter.*;
import frc.robot.utility.shooting.*;
import java.util.List;
import org.junit.jupiter.api.*;

class FuelShootCommandTest {
    class FakeShooter extends Shooter {
        double measured = 3000;
        boolean connected = true;
        FakeShooter() { super(new ShooterIO() {}); }
        @Override public boolean atTarget() { return true; }
        @Override public double getCurrentRPM() { return measured; }
        @Override public boolean isHardwareReady() { return connected; }
    }
    class FakeIndexer extends Indexer {
        boolean connected = true;
        FakeIndexer() { super(new IndexerIO() {}); }
        @Override public boolean isTunnelReady() { return connected; }
    }
    FakeShooter shooter;
    FakeIndexer indexer;
    boolean aimReady, pit;
    Pose2d pose;
    ChassisVelocities speeds;
    FuelShootCommand command;

    @BeforeAll static void hal() { assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting(); }
    @BeforeEach void setup() {
        org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Preferences").getEntry(LaunchSpeedTuning.PREFERENCE_KEY).unpublish();
        Dashboard.putNumber(FuelShootCommand.LAUNCH_COEFFICIENT_KEY, 1.0);
        SimHooks.pauseTiming();
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
        pose = new Pose2d(Constants.FieldConstants.BLUE_HUB_CENTER.getX() - 3.5,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(), new Rotation2d());
        speeds = new ChassisVelocities();
        shooter = new FakeShooter(); indexer = new FakeIndexer();
        aimReady = false; pit = false;
        Dashboard.putBoolean("Fuel/Calibration Mode", true);
        Dashboard.putNumber("Fuel/Test Flywheel RPM", 3000);
        Dashboard.putNumber("Fuel/Test Tunnel RPM", 1500);
    }
    void start(FuelShotModel model) {
        command = new FuelShootCommand(shooter, indexer, () -> pose, () -> speeds,
            new Command() {}, () -> aimReady, () -> pit, model, "No calibration");
        command.initialize();
    }
    void cycles(int count) {
        for (int i = 0; i < count; i++) { command.execute(); SimHooks.stepTiming(0.02); }
    }
    @AfterEach void cleanup() {
        org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Preferences").getEntry(LaunchSpeedTuning.PREFERENCE_KEY).unpublish();
        Dashboard.getEntry(FuelShootCommand.LAUNCH_COEFFICIENT_KEY).clearPersistent();
        Dashboard.putNumber(FuelShootCommand.LAUNCH_COEFFICIENT_KEY, 1.0);
        if (command != null) command.end(true);
        CommandScheduler.getInstance().unregisterSubsystem(shooter, indexer);
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }
    @Test void oneHoldRequiresAimMeasuredSpeedAndDwellThenStopsImmediately() {
        start(null); cycles(15);
        assertEquals(3000, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
        aimReady = true; cycles(2);
        assertEquals(0, indexer.getTunnelTargetRPM());
        cycles(10); assertEquals(1500, indexer.getTunnelTargetRPM());
        shooter.measured = 2700; cycles(1);
        assertEquals(0, indexer.getTunnelTargetRPM());
        shooter.measured = 3000; cycles(10);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        aimReady = false; cycles(1); assertEquals(0, indexer.getTunnelTargetRPM());
        aimReady = true; cycles(10); command.end(false);
        assertEquals(0, indexer.getTunnelTargetRPM()); assertEquals(0, shooter.getGoalRPM());
    }
    @Test void alignedTurnRateNoiseDoesNotInterruptAnActiveVolley() {
        start(null);
        double tolerance = Constants.DrivebaseConstants.HUB_AIM_TOLERANCE_RADIANS;
        aimReady = frc.robot.commands.swervedrive.drivebase.AimAtHub.isSettled(
            0, Math.toRadians(4), tolerance, false);
        cycles(15);
        assertTrue(command.isFeeding());
        for (double speed : new double[] {5.1, 4.9, -5.5, 6, -7.9}) {
            aimReady = frc.robot.commands.swervedrive.drivebase.AimAtHub.isSettled(
                0, Math.toRadians(speed), tolerance, aimReady);
            cycles(1);
            assertTrue(command.isFeeding());
            assertEquals(1500, indexer.getTunnelTargetRPM());
        }
        aimReady = frc.robot.commands.swervedrive.drivebase.AimAtHub.isSettled(
            tolerance + 0.01, 0, tolerance, aimReady);
        cycles(1);
        assertFalse(command.isFeeding());
        assertEquals(0, indexer.getTunnelTargetRPM());
        aimReady = true;
        cycles(2);
        assertFalse(command.isFeeding());
        cycles(10);
        assertTrue(command.isFeeding());
    }

    @Test void outsideZonePassUsesFixedSpeedAndSharedSixtyRpmGate() {
        pose = new Pose2d(Constants.FieldConstants.BLUE_ZONE_X + 1, 4, new Rotation2d(Math.PI));
        start(new FuelShotModel(LaunchCalibration.ideal()));
        aimReady = true;
        shooter.measured = 2541;
        cycles(15);
        assertEquals(2600, shooter.getGoalRPM());
        assertTrue(command.isFeeding());
        shooter.measured = 2539;
        cycles(1);
        assertFalse(command.isFeeding());
        aimReady = false;
        shooter.measured = 2600;
        cycles(15);
        assertFalse(command.isFeeding());
    }

    @Test void autonomousUsesTrajectoryEvenInCalibrationAndStopsOutsideAuto() {
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        var model = new FuelShotModel(LaunchCalibration.ideal());
        var solution = model.solve(3.5);
        assertTrue(solution.valid());
        boolean[] stopped = {false};
        aimReady = true;
        shooter.measured = solution.rpm();
        command = new FuelShootCommand(shooter, indexer, () -> pose, () -> speeds,
            new Command() {}, () -> aimReady, () -> pit, model, "Ideal", true, () -> stopped[0]);
        command.initialize();
        cycles(15);
        assertEquals(solution.rpm(), shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
        stopped[0] = true;
        cycles(15);
        assertTrue(command.isFeeding());
        assertEquals(1500, indexer.getTunnelTargetRPM());
        pose = new Pose2d(Constants.FieldConstants.BLUE_HUB_CENTER.getX() - 0.5,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(), new Rotation2d());
        cycles(15);
        assertFalse(command.isFeeding());
        assertEquals(0, indexer.getTunnelTargetRPM());
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
        cycles(1);
        assertEquals(0, shooter.getGoalRPM());
    }

    @Test void fixedCoefficientIgnoresDashboardAndLegacyPreferences() {
        org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Preferences").getEntry(LaunchSpeedTuning.PREFERENCE_KEY).setDouble(1.4);
        Dashboard.putNumber(FuelShootCommand.LAUNCH_COEFFICIENT_KEY, 0.8);
        Dashboard.getEntry(FuelShootCommand.LAUNCH_COEFFICIENT_KEY).setPersistent();
        FuelShootCommand.publishLaunchSpeedCoefficient();
        assertEquals(1.025, LaunchSpeedTuning.update());
        assertFalse(Dashboard.getEntry(FuelShootCommand.LAUNCH_COEFFICIENT_KEY).isPersistent());
        for (double request : new double[] {0.5, 1.5, Double.NaN}) {
            Dashboard.putNumber(FuelShootCommand.LAUNCH_COEFFICIENT_KEY, request);
            assertEquals(1.025, LaunchSpeedTuning.update());
        }
        assertEquals(1.4, org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Preferences").getEntry(LaunchSpeedTuning.PREFERENCE_KEY).getDouble(0));
    }

    @Test void dashboardEditsCannotChangeAnActiveCalculatorShot() {
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        var model = new FuelShotModel(LaunchCalibration.ideal());
        var expected = model.solve(3.5);
        assertTrue(expected.valid());
        start(model);
        aimReady = true;
        shooter.measured = expected.rpm();
        cycles(15);
        assertEquals(expected.rpm(), shooter.getGoalRPM(), 1e-6);
        assertTrue(command.isFeeding());
        Dashboard.putNumber(FuelShootCommand.LAUNCH_COEFFICIENT_KEY, 1.5);
        org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Preferences").getEntry(LaunchSpeedTuning.PREFERENCE_KEY).setDouble(.5);
        cycles(15);
        assertEquals(expected.rpm(), shooter.getGoalRPM(), 1e-6);
        assertEquals(1.025, Dashboard.getNumber("Shooter/Applied Launch Speed Coefficient", 0));
        assertTrue(command.isFeeding());
    }

    @Test void motionAlliancePitFaultsAndDisableBlockFeed() {
        start(null); aimReady = true;
        speeds = new ChassisVelocities(0.3, 0, 0); cycles(10);
        assertEquals(3000, shooter.getGoalRPM(), 1e-6); // Spin while approaching.
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        speeds = new ChassisVelocities(); cycles(10);
        pit = true; cycles(1); assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, shooter.getGoalRPM());
        pit = false; indexer.connected = false; cycles(10);
        assertEquals(0, indexer.getTunnelTargetRPM());
        indexer.connected = true; shooter.connected = false; cycles(10);
        assertEquals(0, indexer.getTunnelTargetRPM());
        shooter.connected = true;
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.notifyNewData(); cycles(10); assertEquals(0, indexer.getTunnelTargetRPM());
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setEnabled(false); DriverStationSim.notifyNewData();
        cycles(10); assertEquals(0, indexer.getTunnelTargetRPM());
    }
    @Test void missingMeasurementsUseExplicitFixedRPMAndBadSettingsStillBlock() {
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        start(null); aimReady = true; cycles(20);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals("Fixed RPM (uncalibrated)", Dashboard.getString("Fuel/Mode", ""));
        assertEquals(1200, indexer.getFloorTargetRPM());
        command.end(false);
        Dashboard.putBoolean("Fuel/Calibration Mode", true);
        Dashboard.putNumber("Fuel/Test Flywheel RPM", Double.NaN);
        start(null); cycles(20);
        assertEquals(0, indexer.getTunnelTargetRPM()); assertEquals(0, shooter.getGoalRPM());
    }
    @Test void tenDegreeEntryLimitAllowsPhotographedRangeWhenReady() {
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        pose = new Pose2d(Constants.FieldConstants.BLUE_HUB_CENTER.getX() - 2.355,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(), new Rotation2d());
        var model = new FuelShotModel(LaunchCalibration.ideal());
        var shot = model.solve(2.355);
        assertTrue(shot.valid());
        assertTrue(model.flight(shot.rpm()).entryDegrees() >= 10);
        assertTrue(model.flight(shot.rpm()).entryDegrees() < 20);
        start(model);
        shooter.measured = shot.rpm();
        aimReady = true;
        cycles(15);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        assertEquals("Ready",
            Dashboard.getString("Fuel/Status", ""));
        assertEquals("Reachable",
            Dashboard.getString("Fuel/Trajectory Status", ""));
    }

    @Test void stationaryAndRotationOnlyKeepOriginalRpmAndReleaseChecks() {
        var model = new FuelShotModel(LaunchCalibration.ideal());
        var baseline = model.solve(3.5);
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        start(model);
        shooter.measured = baseline.rpm();
        aimReady = true;
        cycles(15);
        assertEquals(baseline.rpm(), shooter.getGoalRPM(), 1e-6);
        assertTrue(command.isFeeding());
        speeds = new ChassisVelocities(0, 0, 0.5);
        // The real aim command owns the existing angular alignment gate.
        aimReady = false;
        cycles(1);
        assertEquals(baseline.rpm(), shooter.getGoalRPM(), 1e-6);
        assertFalse(command.isFeeding());
    }

    @Test void normalModeCommandsCalibratedShotAndUsesRealTunnel() {
        var model = new FuelShotModel(new LaunchCalibration(List.of(
            new LaunchCalibration.Point(1000, 2.66, Double.NaN),
            new LaunchCalibration.Point(2500, 6.65, Double.NaN),
            new LaunchCalibration.Point(3800, 10.11, Double.NaN)), 1400));
        var shot = model.solve(3.5);
        assertTrue(shot.valid());
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        start(model); aimReady = true; shooter.measured = shot.rpm();
        cycles(15);
        assertEquals(shot.rpm(), shooter.getGoalRPM(), 1e-6);
        assertEquals(1400, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        shooter.measured = 1000; cycles(1);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());
    }
}
