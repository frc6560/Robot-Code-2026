// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.driverstation.DriverStation;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.DataLogManager;
import com.ctre.phoenix6.SignalLogger;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Constants.LimelightConstants;
import frc.robot.diagnostics.MotorInventory;
import frc.robot.utility.Dashboard;
import org.wpilib.driverstation.DriverStationDisplay;

import frc.robot.utility.LimelightHelpers;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to each mode, as
 * described in the TimedRobot documentation. If you change the name of this class or the package after creating this
 * project, you must also update the build.gradle file in the project.
 */
public class Robot extends TimedRobot
{

  private static Robot   instance;
  private        Command m_autonomousCommand;

  private RobotContainer m_robotContainer;

  private Timer disabledTimer;
  private final boolean diagnosticsOnly = isReal()
      && Boolean.parseBoolean(System.getProperty("robot.diagnosticsOnly", "true"));
  private MotorInventory inventory;
  private long heartbeat;
  private double nextHeartbeat;
  public Robot()
  {
    // Disable vendor file recording before constructing hardware.
    SignalLogger.enableAutoLogging(false);
    SignalLogger.stop();
    DataLogManager.stop();
    instance = this;
    disabledTimer = new Timer();
    if (diagnosticsOnly) {
      System.out.println("READ-ONLY INVENTORY: joystick control is inactive; no mechanism controls are initialized.");
      inventory = new MotorInventory();
    }
    else m_robotContainer = new RobotContainer();
    System.out.println("ROBOT-CODE-2026 / SYSTEMCORE 2027: "
        + (diagnosticsOnly ? "READ-ONLY PREFLIGHT" : "FULL ROBOT CONTROLS"));
    Dashboard.putString("Systemcore/Program", "Full Robot-Code-2026 project, WPILib 2027 alpha8");
    Dashboard.putBoolean("Systemcore/DiagnosticsOnly", diagnosticsOnly);
    Dashboard.putString("Systemcore/ControlStatus", diagnosticsOnly
        ? "READ-ONLY INVENTORY: joystick control inactive"
        : "Full robot controls initialized");
  }

  public static Robot getInstance()
  {
    return instance;
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics that you want ran
   * during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic()
  {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    heartbeat++;
    double now = Timer.getTimestamp();
    if (inventory != null) inventory.periodic();
    if (now >= nextHeartbeat) {
      nextHeartbeat = now + 1;
      Dashboard.putNumber("Systemcore/Heartbeat", heartbeat);
      Dashboard.putNumber("Systemcore/UptimeSeconds", now);
      Dashboard.putBoolean("Systemcore/DriverStationAttached", org.wpilib.driverstation.RobotState.isDSAttached());
      DriverStationDisplay.addData("Program", diagnosticsOnly ? "READ-ONLY PREFLIGHT" : "FULL ROBOT CONTROLS");
      DriverStationDisplay.addData("Heartbeat", heartbeat);
      DriverStationDisplay.updateLines();
      Dashboard.update();
    }
    if (m_robotContainer == null) return;
    frc.robot.utility.shooting.LaunchSpeedTuning.update();
    CommandScheduler.getInstance().run();
    m_robotContainer.updateShotDashboard();
  }

  /**
   * This function is called once each time the robot enters Disabled mode.
   */
  @Override
  public void disabledInit()
  {
    disabledTimer.reset();
    disabledTimer.start();
  }

  @Override
  public void disabledPeriodic()
  {
    if (m_robotContainer == null) return;
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME))
    {
      disabledTimer.stop();
      disabledTimer.reset();
    }
    for(String limelightName : LimelightConstants.LIMELIGHT_NAMES){
      LimelightHelpers.SetIMUMode(limelightName, 1);
    }
  }

  /**
   * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit()
  {
    if (m_robotContainer == null) return;
    m_robotContainer.disablePitCoastMode();

    for(String limelightName : LimelightConstants.LIMELIGHT_NAMES){
      LimelightHelpers.SetIMUMode(limelightName, 4);
    }

    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /**
   * This function is called periodically during autonomous.
   */
  @Override
  public void autonomousPeriodic()
  {
  }

  @Override
  public void teleopInit()
  {
    if (m_robotContainer == null) {
      DriverStationErrors.reportWarning(
          "Teleop requested in READ-ONLY INVENTORY mode: drivetrain and joystick bindings are not initialized.", false);
      return;
    }
    m_robotContainer.disablePitCoastMode();
    if (m_autonomousCommand != null)
    {
      m_autonomousCommand.cancel();
    } else
    {
      CommandScheduler.getInstance().cancelAll();
    }

    for(String limelightName : LimelightConstants.LIMELIGHT_NAMES){
      LimelightHelpers.SetIMUMode(limelightName, 4);
    }
  }

  /**
   * This function is called periodically during operator control.
   */
  @Override
  public void teleopPeriodic()
  {
  }

  @Override
  public void utilityInit()
  {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /**
   * This function is called periodically during test mode.
   */
  @Override
  public void utilityPeriodic()
  {
  }

  /**
   * This function is called once when the robot is first started up.
   */
  @Override
  public void simulationInit()
  {
  }

  @Override
  public void simulationPeriodic()
  {
    if (m_robotContainer != null) m_robotContainer.simulationPeriodic(DEFAULT_PERIOD);
  }
}
