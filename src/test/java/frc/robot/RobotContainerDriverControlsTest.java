package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import java.lang.reflect.Field;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.XboxController;
import frc.robot.utility.Dashboard;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.command2.CommandScheduler;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.intake.Intake;

class RobotContainerDriverControlsTest {
    private static final int DRIVER_PORT = Constants.OperatorConstants.DRIVER_CONTROLLER_PORT;
    private static final int BUTTON_BOARD_PORT = Constants.OperatorConstants.BUTTON_BOARD_PORT;
    @BeforeAll static void initializeHal() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
        TestDrivetrain.useForRobotContainer();
    }
    @AfterEach void resetState() {
        CommandScheduler.getInstance().cancelAll();
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        // Fake camera frames stay in NetworkTables; clear them so the next test's vision ignores them.
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
        for (String camera : Constants.LimelightConstants.LIMELIGHT_NAMES) {
            nt.getTable(camera).getEntry("botpose_wpiblue").setDoubleArray(new double[0]);
            nt.getTable(camera).getEntry("botpose_orb_wpiblue").setDoubleArray(new double[0]);
        }
    }

    @Test void driverControlsOwnIntakeAimAndManualFeed() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.setJoystickAxesMaximumIndex(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonsMaximumIndex(DRIVER_PORT, 11);
        DriverStationSim.setJoystickGamepadType(DRIVER_PORT, org.wpilib.driverstation.GenericHID.HIDType.XBOX_ONE.value);
        DriverStationSim.setJoystickButtonsMaximumIndex(BUTTON_BOARD_PORT, 10);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        assertEquals("Blue Center", container.getAutonomousCommand().getName());
        // This test checks button ownership and fixed-RPM feeding, not the trajectory solver.
        Dashboard.putBoolean("Fuel/Calibration Mode", true);
        Dashboard.putNumber("Fuel/Test Flywheel RPM", 3000);
        container.getDrivebase().resetOdometry(new Pose2d());
        Shooter shooter = getField(container, "shooter", Shooter.class);
        Indexer indexer = getField(container, "indexer", Indexer.class);
        runCycles(4);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        setBoard(11, true);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        setBoard(11, false);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());

        assertIdleAt(container, shooter, AllianceStationID.BLUE_1, 0.0, 1000);
        assertIdleAt(container, shooter, AllianceStationID.BLUE_1, 4.70, 0);
        assertIdleAt(container, shooter, AllianceStationID.RED_1, 16.0, 1000);
        assertIdleAt(container, shooter, AllianceStationID.RED_1, 11.80, 0);
        assertIdleAt(container, shooter, AllianceStationID.UNKNOWN, 0.0, 0);

        Intake intake = getField(container, "intake", Intake.class);
        // LT collects without feeding either indexer. Release stops the rack too.
        setTrigger(XboxController.Axis.LEFT_TRIGGER, true);
        assertTrue(getField(intake, "rackRequested", Boolean.class));
        assertEquals(Constants.IntakeConstants.EXTENDED_POSITION_ROTATIONS,
            Dashboard.getNumber("Intake/DeployTargetRotations", -1));
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.LEFT_TRIGGER, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        setTrigger(XboxController.Axis.LEFT_TRIGGER, true);
        setButton(XboxController.Button.RIGHT_BUMPER, true);
        assertEquals(0, Dashboard.getNumber("Intake/DeployTargetRotations", -1));
        assertTrue(getField(intake, "rackRequested", Boolean.class));
        setButton(XboxController.Button.RIGHT_BUMPER, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, Dashboard.getNumber("Intake/DeployTargetRotations", -1));
        setTrigger(XboxController.Axis.LEFT_TRIGGER, false);

        // Releasing RB must not create a fresh extension press from a held LT.
        setButton(XboxController.Button.RIGHT_BUMPER, true);
        setTrigger(XboxController.Axis.LEFT_TRIGGER, true);
        setButton(XboxController.Button.RIGHT_BUMPER, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, Dashboard.getNumber("Intake/DeployTargetRotations", -1));
        setTrigger(XboxController.Axis.LEFT_TRIGGER, false);

        setButton(XboxController.Button.LEFT_BUMPER, true);
        assertEquals(-Constants.IntakeConstants.ROLLER_RPM * Constants.IntakeConstants.ROLLER_GEARING,
            Dashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 0));
        assertEquals(-Constants.IndexerConstants.FLOOR_RUNNING_RPM, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        setTrigger(XboxController.Axis.LEFT_TRIGGER, true);
        assertEquals(-Constants.IntakeConstants.ROLLER_RPM * Constants.IntakeConstants.ROLLER_GEARING,
            Dashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 0));
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertEquals(-Constants.IndexerConstants.FLOOR_RUNNING_RPM, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        setTrigger(XboxController.Axis.LEFT_TRIGGER, false);
        setButton(XboxController.Button.LEFT_BUMPER, false);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, Dashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 99));

        setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        runCycles(150);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertEquals(3000, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM()); // Unknown alliance: spin, but do not feed.
        assertEquals(0, indexer.getFloorTargetRPM());
        assertTrue(getField(intake, "rackRequested", Boolean.class));
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(intake));
        setBoard(3, false);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        // Keep RT held: aiming remains active and the rack holds its retracted encoder target.
        SimHooks.pauseTiming();
        try {
            for (int i = 0; i < 130; i++) {
                SimHooks.stepTiming(0.02);
                runCycles(1);
            }
            assertTrue(intake.atDeployTarget());
            for (int i = 0; i < 150; i++) {
                SimHooks.stepTiming(0.02);
                runCycles(1);
            }
            assertTrue(intake.atDeployTarget());
            assertEquals(0, Dashboard.getNumber("Intake/DeployAppliedVolts", 99));
            assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        } finally {
            SimHooks.resumeTiming();
        }
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        runCycles(3); // Releasing RT stops retraction and resets its current allowance.
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());

        // A new hold starts the combined command again; Y is no longer needed.
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertEquals(3000, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);

        // Explicit operator feed runs both indexers; RB still takes ownership.
        setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        assertEquals(0, indexer.getTunnelTargetRPM()); // Held board input cannot resume after RB release.
        setBoard(3, false); setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setBoard(3, false);

        // Midzone has zero idle, but explicit RT still requests the passing flywheel RPM.
        assertIdleAt(container, shooter, AllianceStationID.BLUE_1, 8.0, 0);
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertEquals(frc.robot.utility.shooting.AlliancePass.RPM, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        runCycles(3);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);

        // A held teleop intake trigger must not cancel the newly scheduled autonomous.
        DriverStationSim.setJoystickAxis(DRIVER_PORT, XboxController.Axis.LEFT_TRIGGER.value, 1.0);
        DriverStationSim.notifyNewData(); runCycles(3);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        var auto = container.getAutonomousCommand();
        CommandScheduler.getInstance().schedule(auto);
        runCycles(4);
        assertTrue(auto.isScheduled());
        assertEquals(1000, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData(); runCycles(4);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
    }
    @Test void xWaitsForAFreshCameraFrameBeforeResettingPose() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setJoystickAxesMaximumIndex(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonsMaximumIndex(DRIVER_PORT, 11);
        DriverStationSim.setJoystickGamepadType(DRIVER_PORT, org.wpilib.driverstation.GenericHID.HIDType.XBOX_ONE.value);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        assertNotNull(getField(container, "shooter", Shooter.class));
        assertNotNull(getField(container, "intake", Intake.class));
        assertNotNull(getField(container, "vision", frc.robot.subsystems.vision.VisionSubsystem.class));
        assertNotNull(container.getAutonomousCommand());
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
        var rightCamera = nt.getTable(Constants.LimelightConstants.RIGHT_CAMERA).getEntry("botpose_wpiblue");
        var predictedPose = nt.getStructTopic("/SmartDashboard/Vision/Right/RawPose", Pose2d.struct)
            .subscribe(Pose2d.ZERO);
        try {
            Pose2d startPose = new Pose2d(1.0, 1.0, new org.wpilib.math.geometry.Rotation2d());
            container.getDrivebase().resetOdometry(startPose);
            rightCamera.setDoubleArray(new double[] {2.5, 3.0, 0, 0, 0, 30, 1000, 1, 0, 2, 0});
            setButton(XboxController.Button.X, true);
            Pose2d poseAfterStaleFrame = container.getDrivebase().getPose();
            assertEquals(startPose.getX(), poseAfterStaleFrame.getX(), 1e-3);
            assertEquals(startPose.getY(), poseAfterStaleFrame.getY(), 1e-3);
            assertEquals(0, poseAfterStaleFrame.getRotation().getDegrees(), 1e-3);

            rightCamera.setDoubleArray(new double[] {2.5, 3.0, 0, 0, 0, 30, 0, 1, 0, 2, 0});
            runCycles(4);
            Pose2d resetPose = container.getDrivebase().getPose();
            assertEquals(2.5, resetPose.getX(), 1e-3);
            assertEquals(3.0, resetPose.getY(), 1e-3);
            assertEquals(30, resetPose.getRotation().getDegrees(), 1e-3);
            assertEquals(resetPose.getX(), predictedPose.get().getX(), 1e-3);
        } finally {
            setButton(XboxController.Button.X, false);
            rightCamera.unpublish();
            predictedPose.close();
        }
    }

    @Test void odometryFusesACachedCameraFrameOnlyOnce() throws Exception {
        RobotContainer container = new RobotContainer();
        var drivebase = container.getDrivebase();
        var drive = drivebase.getSwerveDrive();
        var vision = getField(container, "vision", frc.robot.subsystems.vision.VisionSubsystem.class);
        var cameraPose = org.wpilib.networktables.NetworkTableInstance.getDefault()
            .getTable(Constants.LimelightConstants.RIGHT_CAMERA).getEntry("botpose_orb_wpiblue");

        try {
            drivebase.resetOdometry(new Pose2d(1.0, 1.0, new org.wpilib.math.geometry.Rotation2d()));
            drive.updateTelemetry();
            cameraPose.setDoubleArray(new double[] {1.5, 1.0, 0, 0, 0, 0, 0, 1, 0, 1, 0});
            drive.updateTelemetry();
            vision.periodic();
            double correctedX = drivebase.getPose().getX();
            assertTrue(correctedX > 1.0 + 1e-3);

            drive.updateTelemetry();
            vision.periodic();
            assertEquals(correctedX, drivebase.getPose().getX(), 1e-3);
        } finally {
            cameraPose.unpublish();
        }
    }

    @Test void yUsesCalculatorWithoutTakingDrivetrain() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setJoystickAxesMaximumIndex(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonsMaximumIndex(DRIVER_PORT, 11);
        DriverStationSim.setJoystickGamepadType(DRIVER_PORT, org.wpilib.driverstation.GenericHID.HIDType.XBOX_ONE.value);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        Shooter shooter = getField(container, "shooter", Shooter.class);
        Indexer indexer = getField(container, "indexer", Indexer.class);
        Intake intake = getField(container, "intake", Intake.class);
        runCycles(4);
        // Y uses the real calculator while manual steering retains the drivetrain.
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        Dashboard.putBoolean("Fuel/Calibration Mode", false);
        container.getDrivebase().resetOdometry(new Pose2d(
            Constants.FieldConstants.BLUE_HUB_CENTER.getX() - 3.5,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(),
            org.wpilib.math.geometry.Rotation2d.fromDegrees(180)));
        var model = getField(container, "fuelShotModel", frc.robot.utility.shooting.FuelShotModel.class);
        model.setLaunchSpeedCoefficient(frc.robot.utility.shooting.LaunchSpeedTuning.update());
        double calculatedRPM = model.solve(3.5).rpm();
        Dashboard.putBoolean("Hub Aim/Active", false);
        setButton(XboxController.Button.Y, true);
        assertEquals("FuelShootManuallyAligned", CommandScheduler.getInstance().requiring(indexer).getName());
        assertEquals(calculatedRPM, shooter.getGoalRPM(), 1e-6);
        assertNotSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(intake));
        assertFalse(Dashboard.getBoolean("Hub Aim/Active", true));
        // Switching from Y to RT takes ownership; releasing RT resumes a still-held Y.
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        assertEquals("FuelShootManuallyAligned", CommandScheduler.getInstance().requiring(indexer).getName());
        setButton(XboxController.Button.Y, false);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());

    }

    @Test void bWaitsForSixtyRpmToleranceWithoutAimOrIntakeAndStopsOnRelease() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.setJoystickAxesMaximumIndex(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonsMaximumIndex(DRIVER_PORT, 11);
        DriverStationSim.setJoystickGamepadType(DRIVER_PORT, org.wpilib.driverstation.GenericHID.HIDType.XBOX_ONE.value);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        Shooter shooter = getField(container, "shooter", Shooter.class);
        Indexer indexer = getField(container, "indexer", Indexer.class);
        Intake intake = getField(container, "intake", Intake.class);
        runCycles(4);
        setButton(XboxController.Button.B, true);
        assertEquals(2400, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        var raw = CommandScheduler.getInstance().requiring(indexer);
        assertEquals("FuelShootRaw2400", raw.getName());
        Field inputsField = Shooter.class.getDeclaredField("inputs");
        inputsField.setAccessible(true);
        var inputs = (frc.robot.subsystems.shooter.ShooterIO.ShooterIOInputs) inputsField.get(shooter);
        inputs.leaderConnected = inputs.followerConnected = true;
        inputs.velocityRadsPerSec = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2341);
        raw.execute();
        assertEquals(1200, indexer.getFloorTargetRPM());
        assertEquals(1500, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2339);
        raw.execute();
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2459);
        raw.execute();
        assertEquals(1500, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2461);
        raw.execute();
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertNotSame(raw, CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertNotSame(raw, CommandScheduler.getInstance().requiring(intake));
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, true);
        assertSame(raw, CommandScheduler.getInstance().requiring(indexer));
        assertEquals(2400, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.RIGHT_TRIGGER, false);
        setButton(XboxController.Button.B, false);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        setButton(XboxController.Button.B, true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData(); runCycles(4);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
    }

    private static void assertIdleAt(RobotContainer container, Shooter shooter,
            AllianceStationID alliance, double x, double expected) {
        DriverStationSim.setAllianceStationId(alliance);
        DriverStationSim.notifyNewData();
        container.getDrivebase().resetOdometry(new Pose2d(x, 4.0, new org.wpilib.math.geometry.Rotation2d()));
        runCycles(4);
        assertEquals(expected, shooter.getGoalRPM(), 1e-6);
    }
    private static void setTrigger(XboxController.Axis axis, boolean pressed) {
        DriverStationSim.setJoystickAxis(DRIVER_PORT, axis.value, pressed ? 1.0 : 0.0);
        DriverStationSim.notifyNewData(); runCycles(4);
    }
    private static void setButton(XboxController.Button button, boolean pressed) {
        DriverStationSim.setJoystickButton(DRIVER_PORT, button.value, pressed);
        DriverStationSim.notifyNewData(); runCycles(4);
    }
    private static void setBoard(int button, boolean pressed) {
        DriverStationSim.setJoystickButton(BUTTON_BOARD_PORT, button, pressed);
        DriverStationSim.notifyNewData(); runCycles(4);
    }
    private static void runCycles(int count) {
        for (int i = 0; i < count; i++) CommandScheduler.getInstance().run();
    }
    private static <T> T getField(Object target, String name, Class<T> type)
            throws ReflectiveOperationException {
        Field field = target.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return type.cast(field.get(target));
    }
}
