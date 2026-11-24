package frc.robot;

import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

import swervelib.SwerveInputStream;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.LimelightConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.autonomous.AutoModeChooser;
import frc.robot.commands.scoring.FuelShootCommand;
import frc.robot.commands.scoring.BackUpAndShootCommand;
import frc.robot.utility.shooting.FuelShotModel;
import frc.robot.utility.shooting.LaunchCalibration;
import frc.robot.autonomous.AutoCommands;

import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIOSim;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.led.LED;
import frc.robot.subsystems.led.LEDIOAddressable;
import frc.robot.subsystems.led.LEDIOSim;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import frc.robot.subsystems.vision.LimelightVision;
import frc.robot.subsystems.vision.VisionSubsystem;
import frc.robot.simulation.FuelSimulation;


public class RobotContainer {
    // Controllers
    private final CommandXboxController driverXbox =
        new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);
    private final Trigger driverLeftTrigger =
        new Trigger(() -> driverTriggerAxis(XboxController.Axis.kLeftTrigger, 4) > 0.5);
    private final Trigger driverRightTrigger =
        new Trigger(() -> driverTriggerAxis(XboxController.Axis.kRightTrigger, 5) > 0.5);
    private final ManualControls m_Controls = new ManualControls(OperatorConstants.BUTTON_BOARD_PORT);

     // The robot's subsystems and commands are defined here...
    private final SwerveSubsystem drivebase  = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
    "swerve/falcon"));
    private final VisionSubsystem vision;

    private final Shooter shooter;
    private final Intake intake;
    private final Indexer indexer;
    private final LED led;
    private final FuelSimulation fuelSimulation;

    private FuelShootCommand shotCommand;
    private Command shotWithIntake;
    private FuelShootCommand manualAlignedShotCommand;
    private Command manualAlignedShotWithIntake;
    private boolean pitCoastMode = false;
    private boolean manualControlsSuppressedAfterAim;
    private final ChassisSpeeds clampedDriverSpeeds = new ChassisSpeeds();
    private final ChassisSpeeds stoppedDriverSpeeds = new ChassisSpeeds();
    private FuelShotModel fuelShotModel;
    private String fuelCalibrationStatus = "No launch measurements: use calibration mode";

    private final AutoCommands factory;
    private final AutoModeChooser autoChooser;

    SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> driverXbox.getLeftY() * -1,
      () -> driverXbox.getLeftX() * -1)
      .withControllerRotationAxis(() -> -driverRightX())
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(1.0)
      .allianceRelativeControl(true);


    public RobotContainer() {
      indexer = new Indexer(Robot.isReal()
          ? new IndexerIOTalonFX(Constants.IndexerConstants.FLOOR_MOTOR_ID,
              Constants.IndexerConstants.FLOOR_SECONDARY_MOTOR_ID, Constants.IndexerConstants.TUNNEL_MOTOR_ID)
          : new IndexerIOSim());

      if (Robot.isReal()) {
        fuelSimulation = null;
        shooter = new Shooter(new ShooterIOTalonFX(), this::inOwnAllianceZone);


        intake = new Intake(new IntakeIOTalonFX());
        led = new LED(new LEDIOAddressable(3, 65), this::isShootingScheduled, this::isShotReady);
      } else {
          ShooterIOSim shooterIO = new ShooterIOSim();
          shooter = new Shooter(shooterIO, this::inOwnAllianceZone);
          fuelSimulation = new FuelSimulation(edu.wpi.first.networktables.NetworkTableInstance.getDefault(),
              drivebase::getPose, drivebase::getRobotVelocity, shooterIO::getRPM,
              indexer::getTunnelRPM, indexer::getTunnelTargetRPM, DriverStation::isEnabled,
              shooterIO::removeEnergy);


          intake = new Intake(new IntakeIOSim());
          led = new LED(new LEDIOSim(65), this::isShootingScheduled, this::isShotReady);
      }

      factory = new AutoCommands(drivebase, intake, shooter);

      List<LimelightVision> limelights = new ArrayList<LimelightVision>();
      for(String name : LimelightConstants.LIMELIGHT_NAMES) {
        Pose3d cameraPose = LimelightConstants.getLimelightPose(name);
        limelights.add(new LimelightVision(drivebase, name, cameraPose));
      }

      vision = new VisionSubsystem(limelights);

      // Idle only inside our alliance zone; crossing out stops idle output.
      shooter.setDefaultCommand(Commands.run(shooter::setIdle, shooter));
      led.setDefaultCommand(Commands.run(() -> {}, led));

      // Takes the shooter from its idle default until cancelled from the dashboard.
      SmartDashboard.putData("Shooter/FF Characterization", shooter.feedforwardCharacterizationCommand());

      fuelShotModel = frc.robot.utility.shooting.PrecomputedShots.load();
      fuelCalibrationStatus = "Ideal wheel/hood formula with tunable speed, spin and aero coefficients";
      SmartDashboard.putString("Fuel/Calibration Status", fuelCalibrationStatus);
      FuelShootCommand.publishLaunchSpeedCoefficient();
      SmartDashboard.putBoolean("Fuel/Calibration Mode", false);
      SmartDashboard.putNumber("Fuel/Test Flywheel RPM", Constants.ShooterConstants.FIXED_SHOT_RPM);
      SmartDashboard.putNumber("Fuel/Test Tunnel RPM", Constants.IndexerConstants.TUNNEL_RUNNING_RPM);
      SmartDashboard.putBoolean("Fuel/Feeding", false);
      autoChooser = new AutoModeChooser(factory, (name, red) -> factory.getCompetitionAuto(name, red, indexer,
          () -> pitCoastMode, fuelShotModel, fuelCalibrationStatus),
          new BackUpAndShootCommand(drivebase, shooter, indexer,
              fuelShotModel, () -> pitCoastMode, fuelCalibrationStatus, factory::followFieldPath));
      SmartDashboard.putData("Auto Chooser", autoChooser.getAutoChooser());
      configureBindings();
    }


    private static final double MAX_SHOOTING_VELOCITY_MPS = 1.2;

    private boolean usesRawMacXboxAxes() {
        int port = OperatorConstants.DRIVER_CONTROLLER_PORT;
        return Robot.isSimulation()
            && "Mac OS X".equals(System.getProperty("os.name"))
            && !DriverStation.getJoystickIsXbox(port)
            && driverXbox.getHID().getAxisCount() == 6
            && "Xbox Wireless Controller".equals(driverXbox.getHID().getName());
    }

    private double driverRightX() {
        // GLFW can expose this controller as raw axes if it has no gamepad mapping for its GUID.
        return usesRawMacXboxAxes() ? driverXbox.getHID().getRawAxis(2) : driverXbox.getRightX();
    }

    private double driverTriggerAxis(XboxController.Axis axis, int rawMacAxis) {
        return usesRawMacXboxAxes() ? (driverXbox.getHID().getRawAxis(rawMacAxis) + 1.0) / 2.0
            : driverXbox.getHID().getRawAxis(axis.value);
    }

    private boolean inOwnAllianceZone() {
        double x = drivebase.getPose().getX();
        return Double.isFinite(x) && DriverStation.getAlliance()
            .map(alliance -> !frc.robot.utility.shooting.AlliancePass.outsideZone(alliance, x))
            .orElse(false);
    }

    private boolean isShotCommandActive() {
        return !driverXbox.b().getAsBoolean()
            && (driverRightTrigger.getAsBoolean() || driverXbox.y().getAsBoolean()
                || isShootingScheduled());
    }

    private boolean isShootingScheduled() {
        return (shotWithIntake != null && shotWithIntake.isScheduled())
            || (manualAlignedShotWithIntake != null && manualAlignedShotWithIntake.isScheduled());
    }

    private boolean isShotReady() {
        return manualAlignedShotWithIntake != null && manualAlignedShotWithIntake.isScheduled()
            ? manualAlignedShotCommand.isReadyToFeed()
            : shotCommand != null && shotCommand.isReadyToFeed();
    }

    /** Same calculator/feed gates as RT; the driver supplies heading and retains drivetrain control. */
    private Command createManualAlignedShotCommand() {
        manualAlignedShotCommand = new FuelShootCommand(shooter, indexer,
            drivebase::getPose, drivebase::getRobotVelocity, Commands.none(), () -> true,
            () -> pitCoastMode, fuelShotModel, fuelCalibrationStatus);
        manualAlignedShotWithIntake = manualAlignedShotCommand
            .alongWith(Commands.startEnd(intake::requestForceRetracted, intake::stop, intake))
            .withName("FuelShootManuallyAligned");
        return manualAlignedShotWithIntake;
    }

    /** Gated shot plus BLine's AimAtHub, which turns the chassis to the hub while the driver translates. */
    private Command createAimedShotCommand() {
        shotCommand = FuelShootCommand.aimedShot(drivebase, shooter, indexer,
            () -> clampSpeedsForShooting(driveAngularVelocity.get()),
            () -> pitCoastMode, fuelShotModel, fuelCalibrationStatus, false);
        shotWithIntake = shotCommand
            .alongWith(Commands.startEnd(intake::requestForceRetracted, intake::stop, intake))
            .withName("FuelShootCommand");
        return shotWithIntake;
    }

    private void cancelShotCommand() {
        if (shotWithIntake != null) {
            CommandScheduler.getInstance().cancel(shotWithIntake);
        }
        if (manualAlignedShotWithIntake != null) {
            CommandScheduler.getInstance().cancel(manualAlignedShotWithIntake);
        }
    }

    /** Fixed-speed shot: no calculator or aim; feed only within the shared RPM tolerance. */
    private Command createRawShotCommand() {
        return Commands.run(() -> {
            shooter.setGoal(2400.0);
            boolean ready = shooter.isHardwareReady() && shooter.withinTolerance(
                frc.robot.utility.shooting.FuelShotConfig.RPM_TOLERANCE);
            indexer.setFloorRPM(ready ? Constants.IndexerConstants.FLOOR_RUNNING_RPM : 0);
            indexer.setTunnelRPM(ready ? Constants.IndexerConstants.TUNNEL_RUNNING_RPM : 0);
        }, shooter, indexer).finallyDo(interrupted -> {
            indexer.stop();
            shooter.stop();
        }).withName("FuelShootRaw2400");
    }

    /** One owner samples the controls so simultaneous holds cannot cancel each other. */
    private Command manualShotCommand(Trigger floor, Trigger feed) {
        return Commands.run(() -> {
            shooter.setIdle();
            indexer.setFloorRPM(floor.getAsBoolean()
                ? Constants.IndexerConstants.FLOOR_RUNNING_RPM : 0.0);
            indexer.setTunnelRPM(feed.getAsBoolean()
                ? Constants.IndexerConstants.TUNNEL_RUNNING_RPM : 0.0);
        }, shooter, indexer).beforeStarting(this::cancelShotCommand).finallyDo(interrupted -> {
            indexer.stop();
            shooter.setIdle();
        });
    }

    private ChassisSpeeds clampSpeedsForShooting(ChassisSpeeds speeds) {
        if (!isShotCommandActive()) {
            return speeds;
        }

        double maxVelocity = MAX_SHOOTING_VELOCITY_MPS;

        double vx = speeds.vxMetersPerSecond;
        double vy = speeds.vyMetersPerSecond;
        double translationSpeed = Math.hypot(vx, vy);

        if (translationSpeed > maxVelocity) {
            double scale = maxVelocity / translationSpeed;
            vx *= scale;
            vy *= scale;
        }

        clampedDriverSpeeds.vxMetersPerSecond = vx;
        clampedDriverSpeeds.vyMetersPerSecond = vy;
        clampedDriverSpeeds.omegaRadiansPerSecond = speeds.omegaRadiansPerSecond;
        return clampedDriverSpeeds;
    }

    private void configureBindings() {
        intake.setTeleopRollerRequest(() -> driverLeftTrigger.getAsBoolean());
        intake.setTeleopOuttakeRequest(() -> driverXbox.leftBumper().getAsBoolean());
        // Both indexers stay stopped unless an explicit command owns them.
        indexer.setDefaultCommand(Commands.run(indexer::stop, indexer));

        Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(
            () -> DriverStation.isTeleopEnabled()
                ? clampSpeedsForShooting(driveAngularVelocity.get())
                : stoppedDriverSpeeds);
        drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
        driveFieldOrientedAnglularVelocity.setName("Driver field-oriented drive");

        // Driver right trigger owns aim/spin/feed and full intake retraction.
        // Manual floor/tunnel controls retain idle; right trigger is the teleop spin-up request.
        Trigger driver2Indexer = new Trigger(() -> m_Controls.getButtonActivated(3));
        Trigger feed = driver2Indexer;
        Trigger floor = feed;

        // Outtake owns intake/indexer and takes priority over intake and shooting.
        Trigger outtake = driverXbox.leftBumper();
        Trigger rackRetract = driverXbox.rightBumper();
        Trigger rackExtend = driverLeftTrigger;
        outtake.and(DriverStation::isTeleopEnabled).and(() -> !pitCoastMode)
            .whileTrue(Commands.startEnd(() -> {
                intake.stop();
                indexer.setTunnelRPM(0);
                indexer.setFloorRPM(-Constants.IndexerConstants.FLOOR_RUNNING_RPM);
            }, () -> {
                intake.stop();
                indexer.stop();
            }, intake, indexer));
        rackRetract
            .and(DriverStation::isTeleopEnabled).and(() -> !pitCoastMode)
            .onTrue(Commands.runOnce(() -> {
                if (outtake.getAsBoolean()) return;
                cancelShotCommand();
                intake.requestForceRetracted();
            }))
            .onFalse(Commands.runOnce(() -> {
                if (DriverStation.isTeleopEnabled()) intake.stop();
            }));
        rackExtend
            .and(DriverStation::isTeleopEnabled).and(() -> !pitCoastMode)
            .onTrue(Commands.runOnce(() -> {
                if (rackRetract.getAsBoolean() || outtake.getAsBoolean()) return;
                cancelShotCommand();
                intake.requestForceExtended();
                intake.setRollersRequested(true);
            }))
            .onFalse(Commands.runOnce(() -> {
                // Mode-transition releases must not clear an autonomous intake request.
                if (DriverStation.isTeleopEnabled()) intake.stop();
            }));
        // Releasing right trigger must stop feeding even if an operator control is held.
        // Require all manual holds to release before an ungated manual shot can start again.
        new Trigger(() -> !driverRightTrigger.getAsBoolean() && !driverXbox.y().getAsBoolean() && !driverXbox.b().getAsBoolean()
            && !floor.getAsBoolean() && !feed.getAsBoolean())
            .onTrue(Commands.runOnce(() -> manualControlsSuppressedAfterAim = false).ignoringDisable(true));
        floor.or(feed)
            .and(DriverStation::isTeleopEnabled)
            .and(() -> !pitCoastMode && !driverRightTrigger.getAsBoolean() && !driverXbox.y().getAsBoolean() && !driverXbox.b().getAsBoolean() && !manualControlsSuppressedAfterAim && !outtake.getAsBoolean())
            .whileTrue(manualShotCommand(floor, feed));

        driverXbox.start().
          onTrue(Commands.runOnce(drivebase::zeroNoAprilTagsGyro, drivebase).ignoringDisable(true));
        driverXbox.a()
          .and(DriverStation::isTeleopEnabled).and(() -> !pitCoastMode)
          .onTrue(Commands.runOnce(intake::confirmFullyExtended, intake));

        // Driver Back/View toggles a zero-output coast mode so every mechanism can be moved by hand.
        driverXbox.back()
          .and(DriverStation::isTeleopEnabled)
          .onTrue(Commands.runOnce(
              this::togglePitCoastMode,
              drivebase, shooter, intake, indexer));

        // --- SHOTS ---
        
        Trigger driverAimedShootTrigger = driverRightTrigger.and(DriverStation::isTeleopEnabled)
            .and(() -> !pitCoastMode && !outtake.getAsBoolean() && !driverXbox.b().getAsBoolean());

        // One held command owns drivetrain, shooter and indexer. Releasing RT cancels all three.
        Command aimedShot = createAimedShotCommand();
        driverAimedShootTrigger.onTrue(Commands.runOnce(() -> manualControlsSuppressedAfterAim = true));
        driverAimedShootTrigger.whileTrue(aimedShot);

        // RT takes priority if both are held; Y never owns or commands the drivetrain.
        Trigger manuallyAlignedShootTrigger = driverXbox.y().and(DriverStation::isTeleopEnabled)
            .and(() -> !pitCoastMode && !outtake.getAsBoolean()
                && !driverRightTrigger.getAsBoolean() && !driverXbox.b().getAsBoolean());
        Command manuallyAlignedShot = createManualAlignedShotCommand();
        manuallyAlignedShootTrigger.onTrue(Commands.runOnce(() -> manualControlsSuppressedAfterAim = true));
        manuallyAlignedShootTrigger.whileTrue(manuallyAlignedShot);

        // B overrides calculator shots; global disable/pit-coast and outtake still take priority.
        Trigger rawShootTrigger = driverXbox.b().and(DriverStation::isTeleopEnabled)
            .and(() -> !pitCoastMode && !outtake.getAsBoolean());
        rawShootTrigger.onTrue(Commands.runOnce(() -> manualControlsSuppressedAfterAim = true));
        rawShootTrigger.whileTrue(createRawShotCommand());

        // Button-board 3 requests manual floor/tunnel feed outside the aimed shot.

        // --- RESETS ---
        Trigger resetPoseTrigger = driverXbox.x().and(() -> !DriverStation.isAutonomousEnabled());
        resetPoseTrigger.onTrue(Commands.run(() -> {}, vision, drivebase)
            .until(vision::tryResetPose).withTimeout(2.0).ignoringDisable(true));
    }

    private void togglePitCoastMode() {
        setPitCoastMode(!pitCoastMode);
    }

    private void setPitCoastMode(boolean enabled) {
        pitCoastMode = enabled;
        drivebase.setPitCoastMode(enabled);
        shooter.setPitCoastMode(enabled);
        intake.setPitCoastMode(enabled);
        indexer.stop();

    }

    /** Restore normal motor control before an autonomous or teleop period begins. */
    public void disablePitCoastMode() {
        if (pitCoastMode) {
            setPitCoastMode(false);
        }
    }


    public Command getAutonomousCommand() {
      return autoChooser.getAutoChooser().getSelected();
    }

    private final FuelShotModel.Shot dashboardShot = FuelShotModel.Shot.invalid();
    private double nextShotDashboard;
    private boolean dashboardAligned;

    /** Passive Elastic readiness summary, available before any shoot-button press. */
    public void updateShotDashboard() {
        double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
        if (now < nextShotDashboard) return;
        nextShotDashboard = now + 0.5;
        SmartDashboard.putNumber("Memory/Shooter/CachedFlights", fuelShotModel.cachedFlightCount());
        SmartDashboard.putNumber("Memory/Shooter/EstimatedCacheBytes", fuelShotModel.estimatedCacheBytes());
        SmartDashboard.putNumber("Memory/Shooter/FlightCalculations", fuelShotModel.flightCalculations());


        var pose = drivebase.getPose();
        var alliance = DriverStation.getAlliance();
        var hub = alliance.orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue
            ? Constants.FieldConstants.BLUE_HUB_CENTER : Constants.FieldConstants.RED_HUB_CENTER;
        var delta = hub.minus(FuelShootCommand.releasePosition(pose));
        double range = delta.getNorm();
        boolean passing = alliance.isPresent() && frc.robot.utility.shooting.AlliancePass.outsideZone(alliance.get(), pose.getX());
        double heading = passing ? frc.robot.utility.shooting.AlliancePass.heading(alliance.get())
            : Math.atan2(delta.getY(), delta.getX());
        double error = edu.wpi.first.math.MathUtil.angleModulus(heading - pose.getRotation().getRadians());
        boolean known = alliance.isPresent() && Double.isFinite(range) && Double.isFinite(error);
        if (known && !passing) fuelShotModel.solveInto(range, dashboardShot);
        boolean reachable = known && (passing || dashboardShot.valid());
        dashboardAligned = known && delta.getNorm() > 1e-6
            && frc.robot.commands.swervedrive.drivebase.AimAtHub.isSettled(error,
                drivebase.getRobotVelocity().omegaRadiansPerSecond,
                passing ? frc.robot.utility.shooting.AlliancePass.ANGLE_TOLERANCE
                    : Constants.DrivebaseConstants.HUB_AIM_TOLERANCE_RADIANS,
                dashboardAligned);
        SmartDashboard.putBoolean("Fuel/Passing Mode", passing);
        SmartDashboard.putBoolean("Fuel/Target Reachable", reachable);
        SmartDashboard.putBoolean("Fuel/Aligned", dashboardAligned);
        SmartDashboard.putNumber("Fuel/Alignment Error Deg", known ? Math.toDegrees(error) : Double.NaN);
        SmartDashboard.putNumber("Fuel/Range M", range);
    }

    public SwerveSubsystem getDrivebase() {
      return drivebase;
    }

    public void simulationPeriodic(double dtSeconds) {
      if (fuelSimulation != null) fuelSimulation.update(dtSeconds);
    }

    public AutoModeChooser getAutoChooser() {
      return autoChooser;
    }
}
