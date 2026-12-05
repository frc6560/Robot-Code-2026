package frc.robot.commands.swervedrive.drivebase;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.Command;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.utility.shooting.AlliancePass;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Points the front of the chassis at the alliance hub while retaining driver-controlled
 * field-relative translation.
 */
public class AimAtHub extends Command {
  private final SwerveSubsystem drivebase;
  private final Supplier<ChassisVelocities> driverSpeeds;
  private final Supplier<Translation2d> releasePosition;
  private final ChassisVelocities commandedSpeeds = new ChassisVelocities();
  private boolean atTarget;
  private double nextTelemetry;

  /** Heading and measured turn rate must be within the acquire/hold tolerances. */
  public boolean isAtTarget() { return atTarget; }
  private final ProfiledPIDController headingController =
      new ProfiledPIDController(
          DrivebaseConstants.HUB_AIM_KP,
          DrivebaseConstants.HUB_AIM_KI,
          DrivebaseConstants.HUB_AIM_KD,
          new TrapezoidProfile.Constraints(
              DrivebaseConstants.HUB_AIM_MAX_ANGULAR_SPEED_RAD_PER_SEC,
              DrivebaseConstants.HUB_AIM_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ));

  public AimAtHub(SwerveSubsystem drivebase, Supplier<ChassisVelocities> driverSpeeds) {
    this(drivebase, driverSpeeds, () -> drivebase.getPose().getTranslation());
  }

  public AimAtHub(SwerveSubsystem drivebase, Supplier<ChassisVelocities> driverSpeeds,
      Supplier<Translation2d> releasePosition) {
    this.drivebase = drivebase;
    this.releasePosition = releasePosition;
    this.driverSpeeds = driverSpeeds;

    headingController.enableContinuousInput(-Math.PI, Math.PI);
    headingController.setTolerance(
        DrivebaseConstants.HUB_AIM_TOLERANCE_RADIANS,
        DrivebaseConstants.HUB_AIM_VELOCITY_TOLERANCE_RAD_PER_SEC);
    addRequirements(drivebase);
  }

  @Override
  public void initialize() {
    atTarget = false;
    nextTelemetry = 0.0;
    headingController.reset(
        drivebase.getPose().getRotation().getRadians(),
        drivebase.getRobotVelocity().omega);
    Dashboard.putBoolean("Hub Aim/Active", true);
    Dashboard.putBoolean("HubAim/Active", true);
    Dashboard.putBoolean("AutoTurn/Active", true);
  }

  @Override
  public void execute() {
    ChassisVelocities speeds = driverSpeeds.get();
    Optional<Alliance> alliance = MatchState.getAlliance();

    if (alliance.isEmpty()) {
      atTarget = false;
      // Retain normal manual rotation if the Driver Station has not supplied an alliance.
      drivebase.driveFieldOriented(speeds);
      double now = org.wpilib.system.Timer.getTimestamp();
      if (org.wpilib.framework.RobotBase.isReal() && now < nextTelemetry) return;
      nextTelemetry = now + 0.5;
      Dashboard.putBoolean("Hub Aim/Has Alliance", false);
      Dashboard.putBoolean("Hub Aim/At Target", false);
      Dashboard.putBoolean("HubAim/HasAlliance", false);
      Dashboard.putBoolean("HubAim/AtTarget", false);
      return;
    }

    Pose2d robotPose = drivebase.getPose();
    Translation2d hub =
        alliance.get() == Alliance.BLUE
            ? FieldConstants.BLUE_HUB_CENTER
            : FieldConstants.RED_HUB_CENTER;
    Translation2d release = releasePosition.get();
    boolean passing = RobotState.isTeleopEnabled()
        && AlliancePass.outsideZone(alliance.get(), robotPose.getX());
    double targetHeading = passing ? AlliancePass.heading(alliance.get())
        : Math.atan2(hub.getY() - release.getY(), hub.getX() - release.getX());
    double headingError =
        MathUtil.angleModulus(targetHeading - robotPose.getRotation().getRadians());
    double headingTolerance = passing ? AlliancePass.ANGLE_TOLERANCE
        : DrivebaseConstants.HUB_AIM_TOLERANCE_RADIANS;
    double measuredOmega = drivebase.getRobotVelocity().omega;
    atTarget = isSettled(headingError, measuredOmega, headingTolerance, atTarget);
    double omega;
    if (Double.isFinite(headingError) && Math.abs(headingError) <= headingTolerance) {
      // Brake inside the heading deadband even while waiting for the chassis to settle.
      // Reset the profile so a noisy turn-rate sample cannot resume an old turn trajectory.
      omega = 0.0;
      headingController.reset(robotPose.getRotation().getRadians(), 0.0);
    } else {
      double feedbackOmega =
          headingController.calculate(robotPose.getRotation().getRadians(), targetHeading);
      omega = feedbackOmega + headingController.getSetpoint().velocity;
    }
    // Keep a final safety bound even if PID feedback briefly exceeds the profile velocity.
    omega =
        Math.clamp(
            omega,
            -DrivebaseConstants.HUB_AIM_MAX_ANGULAR_SPEED_RAD_PER_SEC,
            DrivebaseConstants.HUB_AIM_MAX_ANGULAR_SPEED_RAD_PER_SEC);

    commandedSpeeds.vx = speeds.vx;
    commandedSpeeds.vy = speeds.vy;
    commandedSpeeds.omega = omega;
    drivebase.driveFieldOriented(commandedSpeeds);

    double now = org.wpilib.system.Timer.getTimestamp();
    if (org.wpilib.framework.RobotBase.isReal() && now < nextTelemetry) return;
    nextTelemetry = now + 0.5;
    Dashboard.putBoolean("Hub Aim/Has Alliance", true);
    Dashboard.putNumber("Hub Aim/Target Heading Deg", Math.toDegrees(targetHeading));
    Dashboard.putNumber(
        "Hub Aim/Heading Error Deg",
        Math.toDegrees(headingError));
    Dashboard.putNumber(
        "Hub Aim/Profile Velocity Deg Per Sec",
        Math.toDegrees(headingController.getSetpoint().velocity));
    Dashboard.putBoolean("Hub Aim/At Target", atTarget);

    Dashboard.putBoolean("HubAim/AtTarget", atTarget);
    Dashboard.putNumber("HubAim/HeadingErrorDeg", Math.toDegrees(headingError));
    Dashboard.putNumber("Hub Aim/Measured Turn Rate Deg Per Sec", Math.toDegrees(measuredOmega));
    Dashboard.putNumber("HubAim/MeasuredOmegaRadPerSec", measuredOmega);
    Dashboard.putNumber("HubAim/CommandedOmegaRadPerSec", omega);

  }

  static boolean isSettled(double headingError, double measuredOmega) {
    return isSettled(headingError, measuredOmega,
        DrivebaseConstants.HUB_AIM_TOLERANCE_RADIANS, false);
  }

  /** Acquire below 5 deg/s; release above 8 deg/s. Heading limits never widen. */
  public static boolean isSettled(double headingError, double measuredOmega,
      double headingTolerance, boolean wasAligned) {
    double velocityTolerance = wasAligned
        ? DrivebaseConstants.HUB_AIM_VELOCITY_RELEASE_TOLERANCE_RAD_PER_SEC
        : DrivebaseConstants.HUB_AIM_VELOCITY_TOLERANCE_RAD_PER_SEC;
    return Double.isFinite(headingError) && Double.isFinite(measuredOmega)
        && Math.abs(headingError) <= headingTolerance
        && Math.abs(measuredOmega) <= velocityTolerance;
  }

  @Override
  public void end(boolean interrupted) {
    atTarget = false;
    commandedSpeeds.vx = 0;
    commandedSpeeds.vy = 0;
    commandedSpeeds.omega = 0;
    drivebase.driveFieldOriented(commandedSpeeds);
    Dashboard.putBoolean("Hub Aim/Active", false);
    Dashboard.putBoolean("Hub Aim/At Target", false);
    Dashboard.putBoolean("HubAim/Active", false);
    Dashboard.putBoolean("HubAim/AtTarget", false);
    Dashboard.putNumber("HubAim/CommandedOmegaRadPerSec", 0.0);
    Dashboard.putBoolean("AutoTurn/Active", false);
    Dashboard.putNumber("AutoTurn/CommandedOmegaRadPerSec", 0.0);
  }
}
