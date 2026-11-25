// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swervedrive;

import org.wpilib.driverstation.DriverStation;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import org.wpilib.driverstation.XboxController;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.FieldConstants;

import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.networktables.PubSubOption;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.networktables.StringSubscriber;
import java.io.File;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;


import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.telemetry.SwerveDriveTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

public class SwerveSubsystem extends SubsystemBase {
  private final SwerveDrive swerveDrive;
  private final StringSubscriber autoChooserSubscriber;
  private boolean initialPoseSet = false;
  private String initialPoseSelection = "";
  private java.util.Optional<Alliance> initialPoseAlliance = java.util.Optional.empty();
  private boolean pitCoastMode = false;

  PIDController m_pidControllerTheta = new PIDController(DrivebaseConstants.ALIGN_ROTATION_KP,
                                                          DrivebaseConstants.ALIGN_ROTATION_KI,
                                                          DrivebaseConstants.ALIGN_ROTATION_KD);

  /**
   * Initialize {@link SwerveDrive} with the directory provided.
   *
   * @param directory Directory of swerve drive config files.
   */
  public SwerveSubsystem(File directory) {
    // Subscribe to the auto chooser's selected value from NetworkTables
    autoChooserSubscriber = NetworkTableInstance.getDefault()
        .getStringTopic("/Tunables/Auto Chooser/selected")
        .subscribe("Idle");

    SwerveParser.parse(directory);
    // The drivetrain is wired to Canivore; retain a deploy-time override for other setups.
    String driveBus = System.getProperty("robot.driveCanBus", DrivebaseConstants.CAN_BUS);
    if (RobotBase.isReal()) {
      if (driveBus.isBlank()) {
        throw new IllegalStateException("Drivetrain CAN bus is empty; use Canivore or another confirmed bus name");
      }
      if (SwerveParser.pidfPropertiesJson.angle.p <= 0) {
        throw new IllegalStateException("2027 steering gains are untuned. Retune modules/pidfproperties.json before full controls; use diagnosticsOnly=true for inventory.");
      }
      SwerveParser.swerveDriveJson.gyro.canbus = driveBus;
      for (var module : SwerveParser.moduleJsons) {
        module.drive.canbus = driveBus;
        module.angle.canbus = driveBus;
        module.absoluteEncoder.canbus = driveBus;
      }
    }
    var cfg = new SwerveDriveConfig()
        .withSubsystem(this)
        .withStartingPose(allianceTestingStart())
        .withMaximumChassisSpeed(MetersPerSecond.of(Constants.MAX_SPEED), RadiansPerSecond.of(2 * Math.PI))
        .withTranslationController(new PIDController(5, 0, 0))
        .withRotationController(new PIDController(DrivebaseConstants.ALIGN_ROTATION_KP,
            DrivebaseConstants.ALIGN_ROTATION_KI, DrivebaseConstants.ALIGN_ROTATION_KD))
        .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.LOW));
    swerveDrive = SwerveParser.createSwerveDrive(cfg);
    configureMotorTelemetry();
    setMotorBrake(true);
  }

  private void configureMotorTelemetry() {
    if (!RobotBase.isReal()) return;
    for (var module : swerveDrive.getModules()) {
      if (module.getDriveMotorController().getMotorController() instanceof TalonFX motor) {
        motor.getStatorCurrent().setUpdateFrequency(2.0);
      }
      if (module.getAzimuthMotorController().getMotorController() instanceof TalonFX motor) {
        BaseStatusSignal.setUpdateFrequencyForAll(2.0, motor.getStatorCurrent(),
            motor.getClosedLoopReferenceSlope());
      }
    }
  }

  private static Pose2d allianceTestingStart() {
    boolean red = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    Pose2d start = red ? FieldConstants.RED_TESTING_START : FieldConstants.BLUE_TESTING_START;
    if (!RobotBase.isSimulation()) return start;
    // Leave the simulated bumpers clear of the hub at the teleop test start.
    return new Pose2d(start.getX() + (red ? 0.15 : -0.15), start.getY(), start.getRotation());
  }

  private final ChassisVelocities alignmentSpeeds = new ChassisVelocities();
  private double nextTelemetry;
  private double nextPoseTelemetry;
  private double simRequestedFieldOmega;
  private static final double POSE_PERIOD_SECONDS = RobotBase.isSimulation() ? 0.05 : 0.5;
  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/SmartDashboard/Swerve/Pose", Pose2d.struct)
      .publish(PubSubOption.periodic(POSE_PERIOD_SECONDS));
  private final StructPublisher<Pose2d> fuelPosePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/SmartDashboard/Fuel/RobotPose", Pose2d.struct)
      .publish(PubSubOption.periodic(POSE_PERIOD_SECONDS));

  @Override
  public void periodic() {
    swerveDrive.updateTelemetry();
    // Re-evaluate only when DS alliance or chooser changes; never continually overwrite vision.
    if (RobotState.isDisabled()
        && (!initialPoseAlliance.equals(MatchState.getAlliance())
            || !initialPoseSelection.equals(autoChooserSubscriber.get()))) {
      initialPoseSet = false;
      initialPoseAlliance = MatchState.getAlliance();
      initialPoseSelection = autoChooserSubscriber.get();
    }
    if (!initialPoseSet && RobotState.isDisabled()) {
      updateInitialPose();
    }

    // Reset flag when entering autonomous so pose can be set again next match
    if (RobotState.isAutonomousEnabled()) {
      initialPoseSet = true;  // Lock in the pose once auto starts
    }

    double now = Timer.getTimestamp();
    if (now >= nextPoseTelemetry) {
      nextPoseTelemetry = now + POSE_PERIOD_SECONDS;
      Pose2d pose = getPose();
      posePublisher.set(pose);
      fuelPosePublisher.set(pose);
      if (RobotBase.isSimulation()) {
        int port = Constants.OperatorConstants.DRIVER_CONTROLLER_PORT;
        int axis = XboxController.Axis.RIGHT_X.value;
        Dashboard.putNumber("Swerve/Sim/DriverRightX",
            DriverStation.getGenericHID(port).getAxesMaximumIndex() >= axis ? DriverStation.getGenericHID(port).getRawAxis(axis) : 0.0);
        Dashboard.putNumber("Swerve/Sim/RequestedFieldOmega", simRequestedFieldOmega);
        Dashboard.putNumber("Swerve/Sim/MeasuredOmega", getRobotVelocity().omega);
      }
    }
    if (now < nextTelemetry) return;
    nextTelemetry = now + 0.5;
    for (var module : swerveDrive.getModules()) {
      String key = "Swerve/" + module.getName();
      Dashboard.putNumber(key + "/AbsoluteEncoderDeg", module.getRawAbsoluteEncoderAngle().in(org.wpilib.units.Units.Degrees));
      var drive = module.getDriveMotorController();
      var steering = module.getAzimuthMotorController();
      Dashboard.putNumber(key + "/Drive/RPM", drive.getRotorVelocity().in(org.wpilib.units.Units.RPM));
      Dashboard.putNumber(key + "/Drive/Volts", drive.getVoltage().in(org.wpilib.units.Units.Volts));
      Dashboard.putNumber(key + "/Drive/Amps", drive.getStatorCurrent().in(org.wpilib.units.Units.Amps));
      Dashboard.putNumber(key + "/Steering/RPM", steering.getRotorVelocity().in(org.wpilib.units.Units.RPM));
      Dashboard.putNumber(key + "/Steering/Volts", steering.getVoltage().in(org.wpilib.units.Units.Volts));
      Dashboard.putNumber(key + "/Steering/Amps", steering.getStatorCurrent().in(org.wpilib.units.Units.Amps));
    }
  }

  /** Rotates to a specified angle while inheriting the chassis's original translational velocity */
  public void rotateToAngle(double targetInRadians){
    if (pitCoastMode) {
      stopAllMotors();
      return;
    }
    m_pidControllerTheta.enableContinuousInput(-Math.PI, Math.PI);

    double currentHeading = getPose().getRotation().getRadians();
    double commandedOmega = m_pidControllerTheta.calculate(currentHeading, targetInRadians);

    ChassisVelocities measured = getFieldVelocity();
    alignmentSpeeds.vx = measured.vx;
    alignmentSpeeds.vy = measured.vy;
    alignmentSpeeds.omega = commandedOmega;
    swerveDrive.setFieldRelativeChassisSpeeds(alignmentSpeeds);
  }

    /** Aligns the robot to face the trench while driving */
    public Command alignToTrenchCommand(){
      m_pidControllerTheta.enableContinuousInput(-Math.PI, Math.PI);

      final double ROT_TOLERANCE = Units.degreesToRadians(2.0);
      double target = MathUtil.angleModulus(getPose().getRotation().getRadians() - (MathUtil.inputModulus(getPose().getRotation().getRadians(), - Math.PI/2 , Math.PI/2)));

      Command alignToTrenchCommand = new FunctionalCommand(
        () -> {},
        () -> {
          rotateToAngle(target);
        },
        (interrupted) -> {
        },
        () -> Math.abs(MathUtil.angleModulus(getPose().getRotation().getRadians() - target)) < ROT_TOLERANCE
      );
      return alignToTrenchCommand;
    }

  @Override
  public void simulationPeriodic(){
    swerveDrive.simIterate();
  }

  /**
   * Updates the initial pose based on the auto chooser selection and alliance.
   * Should only be called once before auto starts.
   */
  private void updateInitialPose() {
    var alliance = MatchState.getAlliance();
    if (alliance.isEmpty()) {
      return;  // Don't set pose yet - alliance unknown
    }

    String selectedAuto = autoChooserSubscriber.get();
    boolean isRed = alliance.get() == Alliance.RED;

    Pose2d startPose;
    switch (selectedAuto) {
      case "Back Up and Shoot":
      case "Backup - Back Up and Shoot":
      case "Blue Left":
      case "Blue Center":
      case "Blue Right":
      case "Red Left":
      case "Red Center":
      case "Red Right":
      case "hub":
      case "human":
      case "non-human":
        // Backup uses the measured pose; competition paths reset their own start when initialized.
        return;
      case "HP Turkish Delight":
        startPose = isRed ? FieldConstants.RED_RIGHT_START : FieldConstants.BLUE_RIGHT_START;
        break;
      case "Depot Turkish Delight":
        startPose = isRed ? FieldConstants.RED_LEFT_START : FieldConstants.BLUE_LEFT_START;
        break;
      case "Idle":
      default:
        startPose = allianceTestingStart();
        break;
    }

    resetOdometry(startPose);
    initialPoseSet = true;
  }

  /**
   * Resets the initial pose flag, allowing the pose to be set again.
   * Call this when preparing for a new match.
   */
  public void resetInitialPoseFlag() {
    initialPoseSet = false;
  }

  /**
   * Returns a Command that centers the modules of the SwerveDrive subsystem.
   *
   * @return a Command that centers the modules of the SwerveDrive subsystem
   */
  public Command centerModulesCommand()
  {
    return run(() -> Arrays.asList(swerveDrive.getModules())
                           .forEach(it -> it.setAzimuthAngle(Rotation2d.ZERO)));
  }

  /**
   * Returns a Command that drives the swerve drive to a specific distance at a given speed.
   *
   * @param distanceInMeters       the distance to drive in meters
   * @param speedInMetersPerSecond the speed at which to drive in meters per second
   * @return a Command that drives the swerve drive to a specific distance at a given speed
   */
  public Command driveToDistanceCommand(double distanceInMeters, double speedInMetersPerSecond)
  {
    ChassisVelocities commandSpeeds = new ChassisVelocities(speedInMetersPerSecond, 0, 0);
    return run(() -> drive(commandSpeeds))
        .until(() -> swerveDrive.getPose().getTranslation().getNorm() >
                     distanceInMeters);
  }

  /**
   * The primary method for controlling the drivebase.  Takes a {@link Translation2d} and a rotation rate, and
   * calculates and commands module states accordingly.  Can use either open-loop or closed-loop velocity control for
   * the wheel velocities.  Also has field- and robot-relative modes, which affect how the translation vector is used.
   *
   * @param translation   {@link Translation2d} that is the commanded linear velocity of the robot, in meters per
   *                      second. In robot-relative mode, positive x is torwards the bow (front) and positive y is
   *                      torwards port (left).  In field-relative mode, positive x is away from the alliance wall
   *                      (field North) and positive y is torwards the left wall when looking through the driver station
   *                      glass (field West).
   * @param rotation      Robot angular rate, in radians per second. CCW positive.  Unaffected by field/robot
   *                      relativity.
   * @param fieldRelative Drive mode.  True for field-relative, false for robot-relative.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative)
  {
    if (pitCoastMode) {
      stopAllMotors();
      return;
    }
    var speed = new ChassisVelocities(translation.getX(), translation.getY(), rotation);
    if (fieldRelative) swerveDrive.setFieldRelativeChassisSpeeds(speed);
    else swerveDrive.setRobotRelativeChassisSpeeds(speed);
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public void driveFieldOriented(ChassisVelocities velocity)
  {
    if (RobotBase.isSimulation()) {
      simRequestedFieldOmega = pitCoastMode ? 0.0 : velocity.omega;
    }
    if (pitCoastMode) {
      stopAllMotors();
      return;
    }
    swerveDrive.setFieldRelativeChassisSpeeds(velocity);
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public Command driveFieldOriented(Supplier<ChassisVelocities> velocity)
  {
    return run(() -> driveFieldOriented(velocity.get()));
  }

  /**
   * Drive according to the chassis robot oriented velocity.
   *
   * @param velocity Robot oriented {@link ChassisVelocities}
   */
  public void drive(ChassisVelocities velocity)
  {
    if (pitCoastMode) {
      stopAllMotors();
      return;
    }
    swerveDrive.setRobotRelativeChassisSpeeds(velocity);
  }


  /**
   * Get the swerve drive kinematics object.
   *
   * @return {@link SwerveDriveKinematics} of the swerve drive.
   */
  public SwerveDriveKinematics getKinematics()
  {
    return swerveDrive.getKinematics();
  }

  /**
   * Resets odometry to the given pose. Gyro angle and module positions do not need to be reset when calling this
   * method.  However, if either gyro angle or module position is reset, this must be called in order for odometry to
   * keep working.
   *
   * @param initialHolonomicPose The pose to set the odometry to
   */
  public void resetOdometry(Pose2d initialHolonomicPose)
  {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }


  /**
   * Gets the current pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose
   */
  public Pose2d getPose()
  {
    return swerveDrive.getPose();
  }

  /**
   * Set chassis speeds with closed-loop velocity control.
   *
   * @param chassisSpeeds Chassis Speeds to set.
   */
  public void setChassisVelocities(ChassisVelocities chassisSpeeds)
  {
    if (pitCoastMode) {
      stopAllMotors();
      return;
    }
    swerveDrive.setRobotRelativeChassisSpeeds(chassisSpeeds);
  }

  /**
   * Post the trajectory to the field.
   *
   * @param trajectory The trajectory to post.
   */
  public void postTrajectory(Trajectory trajectory)
  {
    swerveDrive.getField2d().getObject("trajectory").setTrajectory(trajectory);
  }

  /**
   * Resets field heading toward the opposing alliance wall, preserving position.
   */
  public void zeroGyro()
  {
    zeroNoAprilTagsGyro();
  }

  public void zeroNoAprilTagsGyro() {
    var alliance = MatchState.getAlliance();
    if (alliance.isEmpty()) {
      DriverStationErrors.reportWarning("Heading reset skipped: Driver Station alliance unknown", false);
      return;
    }
    resetOdometry(new Pose2d(getPose().getTranslation(),
        Rotation2d.fromDegrees(alliance.get() == Alliance.RED ? 180 : 0)));
  }


  /**
   * Sets the drive motors to brake/coast mode.
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake)
  {
    for (var module : swerveDrive.getModules()) {
      module.getDriveMotorController().setZeroPower(brake ? MotorMode.BRAKE : MotorMode.COAST);
      module.getAzimuthMotorController().setZeroPower(brake ? MotorMode.BRAKE : MotorMode.COAST);
    }
  }

  /**
   * Stops all drive and steering outputs and toggles every swerve motor between coast and its
   * normal brake mode. Unlike disabling the robot, this mode can be toggled while teleop remains
   * enabled so the modules and wheels can be moved by hand.
   */
  public void setPitCoastMode(boolean enabled)
  {
    pitCoastMode = enabled;
    stopAllMotors();
    Arrays.asList(swerveDrive.getModules()).forEach(module -> {
      module.getDriveMotorController().setZeroPower(enabled ? MotorMode.COAST : MotorMode.BRAKE);
      module.getAzimuthMotorController().setZeroPower(enabled ? MotorMode.COAST : MotorMode.BRAKE);
    });
  }

  private void stopAllMotors()
  {
    Arrays.asList(swerveDrive.getModules()).forEach(module -> {
      module.getDriveMotorController().setDutyCycle(0.0);
      module.getAzimuthMotorController().setDutyCycle(0.0);
    });
  }

  /**
   * Gets the current yaw angle of the robot, as reported by the swerve pose estimator in the underlying drivebase.
   * Note, this is not the raw gyro reading, this may be corrected from calls to resetOdometry().
   *
   * @return The yaw angle
   */
  public Rotation2d getHeading()
  {
    return getPose().getRotation();
  }

  /**
   * Gets the current field-relative velocity (x, y and omega) of the robot
   *
   * @return A ChassisVelocities object of the current field-relative velocity
   */
  public ChassisVelocities getFieldVelocity()
  {
    return swerveDrive.getFieldRelativeSpeed();
  }

  /**
   * Gets the current velocity (x, y and omega) of the robot
   *
   * @return A {@link ChassisVelocities} object of the current velocity
   */
  public ChassisVelocities getRobotVelocity()
  {
    return swerveDrive.getRobotRelativeSpeed();
  }

  /**
   * Lock the swerve drive to prevent it from moving.
   */
  public void lock()
  {
    swerveDrive.lockPose();
  }

  /**
   * Gets the current pitch angle of the robot, as reported by the imu.
   *
   * @return The heading as a {@link Rotation2d} angle
   */
  public Rotation2d getPitch()
  {
    return Rotation2d.fromRadians(swerveDrive.getGyroRotation3d().getY());
  }

  /**
   * Add a fake vision reading for testing purposes.
   */
  public void addFakeVisionReading()
  {
    swerveDrive.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(65)), Timer.getTimestamp());
  }

  /**
   * Gets the swerve drive object.
   *
   * @return {@link SwerveDrive}
   */
  public SwerveDrive getSwerveDrive()
  {
    return swerveDrive;
  }
}
