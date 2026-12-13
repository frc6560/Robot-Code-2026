// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.utility.Dashboard;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.DataLogManager;
import com.ctre.phoenix6.SignalLogger;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Constants.LimelightConstants;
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

  private final RobotContainer m_robotContainer;

  private final Timer disabledTimer;
  public Robot()
  {
    // Use WPILib's log for NetworkTables and Driver Station data.
    SignalLogger.enableAutoLogging(false);
    SignalLogger.stop();
    DataLogManager.start("/home/systemcore/logs");
    DriverStation.startDataLog(DataLogManager.getLog());
    instance = this;
    // WPILib 2027 initializes the robot in its constructor instead of robotInit().
    m_robotContainer = new RobotContainer();
    disabledTimer = new Timer();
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
    frc.robot.utility.shooting.LaunchSpeedTuning.update();
    CommandScheduler.getInstance().run();
    m_robotContainer.updateShotDashboard();
    Dashboard.update();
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
    m_robotContainer.simulationPeriodic(DEFAULT_PERIOD);
  }
}
