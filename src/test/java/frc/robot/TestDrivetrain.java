package frc.robot;

import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.io.File;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Filesystem;

/**
 * One drivetrain for the whole test run. YAMS gives every swerve motor named alerts and does not
 * release all of them on close, so building a second drivetrain in the same test run fails with
 * "Alert already allocated".
 */
public final class TestDrivetrain {
    private static SwerveSubsystem drive;

    private TestDrivetrain() {}

    /** The shared drivetrain, registered with the scheduler and with no default command left over. */
    public static synchronized SwerveSubsystem get() {
        if (drive == null) {
            drive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/falcon"));
        }
        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.unregisterSubsystem(drive);
        scheduler.registerSubsystem(drive);
        // An earlier test may have left the simulated robot moving or turning; stop it so a new
        // test starts from rest and its odometry does not drift after resetOdometry().
        drive.drive(new ChassisVelocities());
        for (int i = 0; i < 25; i++) {
            SimHooks.stepTiming(0.02);
            drive.simulationPeriodic();
        }
        return drive;
    }

    /** Makes every new RobotContainer use the shared drivetrain. */
    public static void useForRobotContainer() {
        RobotContainer.drivebaseFactory = TestDrivetrain::get;
    }
}
