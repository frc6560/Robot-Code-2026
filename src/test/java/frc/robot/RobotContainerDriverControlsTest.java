package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import java.lang.reflect.Field;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.intake.Intake;

class RobotContainerDriverControlsTest {
    private static final int DRIVER_PORT = Constants.OperatorConstants.DRIVER_CONTROLLER_PORT;
    private static final int BUTTON_BOARD_PORT = Constants.OperatorConstants.BUTTON_BOARD_PORT;
    @BeforeAll static void initializeHal() { assertTrue(HAL.initialize(500, 0)); }
    @AfterEach void resetState() {
        CommandScheduler.getInstance().cancelAll();
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    @Test void driverControlsOwnIntakeAimAndManualFeed() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setAllianceStationId(AllianceStationID.Unknown);
        DriverStationSim.setJoystickAxisCount(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonCount(DRIVER_PORT, 10);
        DriverStationSim.setJoystickIsXbox(DRIVER_PORT, true);
        DriverStationSim.setJoystickButtonCount(BUTTON_BOARD_PORT, 11);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        assertEquals("Blue Center", container.getAutonomousCommand().getName());
        // This test checks button ownership and fixed-RPM feeding, not the trajectory solver.
        SmartDashboard.putBoolean("Fuel/Calibration Mode", true);
        SmartDashboard.putNumber("Fuel/Test Flywheel RPM", 3000);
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

        assertIdleAt(container, shooter, AllianceStationID.Blue1, 0.0, 1000);
        assertIdleAt(container, shooter, AllianceStationID.Blue1, 4.70, 0);
        assertIdleAt(container, shooter, AllianceStationID.Red1, 16.0, 1000);
        assertIdleAt(container, shooter, AllianceStationID.Red1, 11.80, 0);
        assertIdleAt(container, shooter, AllianceStationID.Unknown, 0.0, 0);

        Intake intake = getField(container, "intake", Intake.class);
        // LT collects without feeding either indexer. Release stops the rack too.
        setTrigger(XboxController.Axis.kLeftTrigger, true);
        assertTrue(getField(intake, "forceExtendRequested", Boolean.class));
        assertEquals(Constants.IntakeConstants.EXTENDED_POSITION_ROTATIONS,
            SmartDashboard.getNumber("Intake/DeployTargetRotations", -1));
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.kLeftTrigger, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        setTrigger(XboxController.Axis.kLeftTrigger, true);
        setButton(XboxController.Button.kRightBumper, true);
        assertEquals(0, SmartDashboard.getNumber("Intake/DeployTargetRotations", -1));
        assertTrue(getField(intake, "forceRetractRequested", Boolean.class));
        setButton(XboxController.Button.kRightBumper, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, SmartDashboard.getNumber("Intake/DeployTargetRotations", -1));
        setTrigger(XboxController.Axis.kLeftTrigger, false);

        // Releasing RB must not create a fresh extension press from a held LT.
        setButton(XboxController.Button.kRightBumper, true);
        setTrigger(XboxController.Axis.kLeftTrigger, true);
        setButton(XboxController.Button.kRightBumper, false);
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, SmartDashboard.getNumber("Intake/DeployTargetRotations", -1));
        setTrigger(XboxController.Axis.kLeftTrigger, false);

        setButton(XboxController.Button.kLeftBumper, true);
        assertEquals(-Constants.IntakeConstants.ROLLER_RPM * Constants.IntakeConstants.ROLLER_GEARING,
            SmartDashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 0));
        assertEquals(-Constants.IndexerConstants.FLOOR_RUNNING_RPM, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        setTrigger(XboxController.Axis.kLeftTrigger, true);
        assertEquals(-Constants.IntakeConstants.ROLLER_RPM * Constants.IntakeConstants.ROLLER_GEARING,
            SmartDashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 0));
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertEquals(-Constants.IndexerConstants.FLOOR_RUNNING_RPM, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.kRightTrigger, false);
        setTrigger(XboxController.Axis.kLeftTrigger, false);
        setButton(XboxController.Button.kLeftBumper, false);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, SmartDashboard.getNumber("Intake/LeftRollerMotorTargetRPM", 99));

        setTrigger(XboxController.Axis.kLeftTrigger, true);
        setButton(XboxController.Button.kA, true);
        assertTrue(intake.isExtensionLimitReached());
        assertTrue(intake.atDeployTarget());
        setButton(XboxController.Button.kA, false);
        setTrigger(XboxController.Axis.kLeftTrigger, false);
        assertFalse(intake.isExtensionLimitReached());

        setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.kRightTrigger, true);
        runCycles(150);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertEquals(3000, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM()); // Unknown alliance: spin, but do not feed.
        assertEquals(0, indexer.getFloorTargetRPM());
        assertTrue(getField(intake, "forceRetractRequested", Boolean.class));
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(intake));
        setBoard(3, false);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        // Keep RT held after the wall spike: aiming remains active but rack output stays off.
        SimHooks.pauseTiming();
        try {
            for (int i = 0; i < 130; i++) {
                SimHooks.stepTiming(0.02);
                runCycles(1);
            }
            assertTrue(intake.isRetractionLimitReached());
            for (int i = 0; i < 150; i++) {
                SimHooks.stepTiming(0.02);
                runCycles(1);
            }
            assertTrue(intake.isRetractionLimitReached());
            assertEquals(0, SmartDashboard.getNumber("Intake/DeployAppliedVolts", 99));
            assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        } finally {
            SimHooks.resumeTiming();
        }
        setTrigger(XboxController.Axis.kRightTrigger, false);
        runCycles(3); // Releasing RT stops retraction and resets its current allowance.
        assertFalse(getField(intake, "rackRequested", Boolean.class));
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());

        // A new hold starts the combined command again; Y is no longer needed.
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertEquals(3000, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.kRightTrigger, false);

        // Explicit operator feed runs both indexers; RB still takes ownership.
        setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        setTrigger(XboxController.Axis.kRightTrigger, false);
        assertEquals(0, indexer.getTunnelTargetRPM()); // Held board input cannot resume after RB release.
        setBoard(3, false); setBoard(3, true);
        assertEquals(1500, indexer.getTunnelTargetRPM());
        assertEquals(1200, indexer.getFloorTargetRPM());
        setBoard(3, false);

        // Midzone has zero idle, but explicit RT still requests the passing flywheel RPM.
        assertIdleAt(container, shooter, AllianceStationID.Blue1, 8.0, 0);
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertEquals(frc.robot.utility.shooting.AlliancePass.RPM, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.kRightTrigger, false);
        runCycles(3);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);

        // A held teleop intake trigger must not cancel the newly scheduled autonomous.
        DriverStationSim.setJoystickAxis(DRIVER_PORT, XboxController.Axis.kLeftTrigger.value, 1.0);
        DriverStationSim.notifyNewData(); runCycles(3);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.notifyNewData();
        var auto = container.getAutonomousCommand();
        auto.schedule();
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
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setJoystickAxisCount(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonCount(DRIVER_PORT, 10);
        DriverStationSim.setJoystickIsXbox(DRIVER_PORT, true);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        assertNotNull(getField(container, "shooter", Shooter.class));
        assertNotNull(getField(container, "intake", Intake.class));
        assertNotNull(getField(container, "vision", frc.robot.subsystems.vision.VisionSubsystem.class));
        assertNotNull(container.getAutonomousCommand());
        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault();
        var rightCamera = nt.getTable(Constants.LimelightConstants.RIGHT_CAMERA).getEntry("botpose_wpiblue");
        var predictedPose = nt.getStructTopic("/SmartDashboard/Vision/Right/RawPose", Pose2d.struct)
            .subscribe(Pose2d.kZero);
        try {
            Pose2d startPose = new Pose2d(1.0, 1.0, new edu.wpi.first.math.geometry.Rotation2d());
            container.getDrivebase().resetOdometry(startPose);
            rightCamera.setDoubleArray(new double[] {2.5, 3.0, 0, 0, 0, 30, 1000, 1, 0, 2, 0});
            setButton(XboxController.Button.kX, true);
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
            setButton(XboxController.Button.kX, false);
            rightCamera.unpublish();
            predictedPose.close();
        }
    }

    @Test void odometryFusesACachedCameraFrameOnlyOnce() throws Exception {
        RobotContainer container = new RobotContainer();
        var drivebase = container.getDrivebase();
        var drive = drivebase.getSwerveDrive();
        var vision = getField(container, "vision", frc.robot.subsystems.vision.VisionSubsystem.class);
        var cameraPose = edu.wpi.first.networktables.NetworkTableInstance.getDefault()
            .getTable(Constants.LimelightConstants.RIGHT_CAMERA).getEntry("botpose_orb_wpiblue");

        drive.stopOdometryThread();
        try {
            drivebase.resetOdometry(new Pose2d(1.0, 1.0, new edu.wpi.first.math.geometry.Rotation2d()));
            drive.updateOdometry();
            cameraPose.setDoubleArray(new double[] {1.5, 1.0, 0, 0, 0, 0, 0, 1, 0, 1, 0});
            drive.updateOdometry();
            vision.periodic();
            double correctedX = drivebase.getPose().getX();
            assertTrue(correctedX > 1.0 + 1e-3);

            drive.updateOdometry();
            vision.periodic();
            assertEquals(correctedX, drivebase.getPose().getX(), 1e-3);
        } finally {
            cameraPose.unpublish();
        }
    }

    @Test void yUsesCalculatorWithoutTakingDrivetrain() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setJoystickAxisCount(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonCount(DRIVER_PORT, 10);
        DriverStationSim.setJoystickIsXbox(DRIVER_PORT, true);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        Shooter shooter = getField(container, "shooter", Shooter.class);
        Indexer indexer = getField(container, "indexer", Indexer.class);
        Intake intake = getField(container, "intake", Intake.class);
        runCycles(4);
        // Y uses the real calculator while manual steering retains the drivetrain.
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        SmartDashboard.putBoolean("Fuel/Calibration Mode", false);
        container.getDrivebase().resetOdometry(new Pose2d(
            Constants.FieldConstants.BLUE_HUB_CENTER.getX() - 3.5,
            Constants.FieldConstants.BLUE_HUB_CENTER.getY(),
            edu.wpi.first.math.geometry.Rotation2d.fromDegrees(180)));
        var model = getField(container, "fuelShotModel", frc.robot.utility.shooting.FuelShotModel.class);
        model.setLaunchSpeedCoefficient(frc.robot.utility.shooting.LaunchSpeedTuning.update());
        double calculatedRPM = model.solve(3.5).rpm();
        SmartDashboard.putBoolean("Hub Aim/Active", false);
        setButton(XboxController.Button.kY, true);
        assertEquals("FuelShootManuallyAligned", CommandScheduler.getInstance().requiring(indexer).getName());
        assertEquals(calculatedRPM, shooter.getGoalRPM(), 1e-6);
        assertNotSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertSame(CommandScheduler.getInstance().requiring(indexer),
            CommandScheduler.getInstance().requiring(intake));
        assertFalse(SmartDashboard.getBoolean("Hub Aim/Active", true));
        // Switching from Y to RT takes ownership; releasing RT resumes a still-held Y.
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertEquals("FuelShootCommand", CommandScheduler.getInstance().requiring(indexer).getName());
        setTrigger(XboxController.Axis.kRightTrigger, false);
        assertEquals("FuelShootManuallyAligned", CommandScheduler.getInstance().requiring(indexer).getName());
        setButton(XboxController.Button.kY, false);
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertEquals(0, indexer.getFloorTargetRPM());

    }

    @Test void bWaitsForSixtyRpmToleranceWithoutAimOrIntakeAndStopsOnRelease() throws Exception {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setAllianceStationId(AllianceStationID.Unknown);
        DriverStationSim.setJoystickAxisCount(DRIVER_PORT, 6);
        DriverStationSim.setJoystickButtonCount(DRIVER_PORT, 10);
        DriverStationSim.setJoystickIsXbox(DRIVER_PORT, true);
        DriverStationSim.notifyNewData();
        RobotContainer container = new RobotContainer();
        Shooter shooter = getField(container, "shooter", Shooter.class);
        Indexer indexer = getField(container, "indexer", Indexer.class);
        Intake intake = getField(container, "intake", Intake.class);
        runCycles(4);
        setButton(XboxController.Button.kB, true);
        assertEquals(2400, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        var raw = CommandScheduler.getInstance().requiring(indexer);
        assertEquals("FuelShootRaw2400", raw.getName());
        Field inputsField = Shooter.class.getDeclaredField("inputs");
        inputsField.setAccessible(true);
        var inputs = (frc.robot.subsystems.shooter.ShooterIO.ShooterIOInputs) inputsField.get(shooter);
        inputs.leaderConnected = inputs.followerConnected = true;
        inputs.velocityRadsPerSec = edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2341);
        raw.execute();
        assertEquals(1200, indexer.getFloorTargetRPM());
        assertEquals(1500, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2339);
        raw.execute();
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2459);
        raw.execute();
        assertEquals(1500, indexer.getTunnelTargetRPM());
        inputs.velocityRadsPerSec = edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(2461);
        raw.execute();
        assertEquals(0, indexer.getTunnelTargetRPM());
        assertNotSame(raw, CommandScheduler.getInstance().requiring(container.getDrivebase()));
        assertNotSame(raw, CommandScheduler.getInstance().requiring(intake));
        assertFalse(getField(intake, "forceRetractRequested", Boolean.class));
        setTrigger(XboxController.Axis.kRightTrigger, true);
        assertSame(raw, CommandScheduler.getInstance().requiring(indexer));
        assertEquals(2400, shooter.getGoalRPM(), 1e-6);
        setTrigger(XboxController.Axis.kRightTrigger, false);
        setButton(XboxController.Button.kB, false);
        assertEquals(0, shooter.getGoalRPM(), 1e-6);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
        setButton(XboxController.Button.kB, true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData(); runCycles(4);
        assertEquals(0, indexer.getFloorTargetRPM());
        assertEquals(0, indexer.getTunnelTargetRPM());
    }

    private static void assertIdleAt(RobotContainer container, Shooter shooter,
            AllianceStationID alliance, double x, double expected) {
        DriverStationSim.setAllianceStationId(alliance);
        DriverStationSim.notifyNewData();
        container.getDrivebase().resetOdometry(new Pose2d(x, 4.0, new edu.wpi.first.math.geometry.Rotation2d()));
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
