package frc.robot.simulation;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArrayPublisher;
import frc.robot.utility.Dashboard;
import frc.robot.Constants.ShotModelConstants;
import frc.robot.utility.shooting.FuelShotConfig;
import frc.robot.utility.shooting.LaunchSpeedTuning;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Unlimited preloaded fuel, released by actual tunnel motion; never bypasses command feed gates. */
public final class FuelSimulation implements AutoCloseable {
    private static final double TUNNEL_ROLLER_RADIUS_METERS = 0.0254;
    private static final double BALL_SPACING_METERS = 1.25 * ShotModelConstants.BALL_DIAMETER_METERS;
    private static final double MAX_BALLS_PER_SECOND = 8.0;
    // Wheel-to-ball contact slips and deforms the foam. Tune after measuring shot droop.
    private static final double TRANSFER_EFFICIENCY = 0.60;
    private final FuelPhysics physics = new FuelPhysics();
    private final Supplier<Pose2d> robotPose;
    private final Supplier<ChassisVelocities> robotVelocity;
    private final DoubleSupplier flywheelRPM, tunnelRPM, tunnelRequestedRPM;
    private final BooleanSupplier enabled;
    private final DoubleConsumer removeFlywheelEnergy;
    private final StructArrayPublisher<Pose3d> publisher;
    private double feedProgress;

    public FuelSimulation(NetworkTableInstance nt, Supplier<Pose2d> robotPose,
            Supplier<ChassisVelocities> robotVelocity, DoubleSupplier flywheelRPM,
            DoubleSupplier tunnelRPM, DoubleSupplier tunnelRequestedRPM, BooleanSupplier enabled,
            DoubleConsumer removeFlywheelEnergy) {
        this.robotPose = robotPose;
        this.robotVelocity = robotVelocity;
        this.flywheelRPM = flywheelRPM;
        this.tunnelRPM = tunnelRPM;
        this.tunnelRequestedRPM = tunnelRequestedRPM;
        this.enabled = enabled;
        this.removeFlywheelEnergy = removeFlywheelEnergy;
        publisher = nt.getStructArrayTopic("/SmartDashboard/Sim/Fuel/Balls", Pose3d.struct)
            .publish(PubSubOption.periodic(0.02));
        publisher.set(new Pose3d[0]);
        Dashboard.putBoolean("Sim/Fuel/InfinitePreload", true);
        Dashboard.putString("Sim/Fuel/Visualization",
            "3D Field: Sim/Fuel/Balls as Game Piece (Fuel); Swerve/Pose as Robot");
        Dashboard.putNumber("Sim/Fuel/WindX MPS", 0);
        Dashboard.putNumber("Sim/Fuel/WindY MPS", 0);
        Dashboard.putNumber("Sim/Fuel/WindZ MPS", 0);
    }

    public FuelPhysics physics() { return physics; }

    public void update(double dt) {
        if (!Double.isFinite(dt) || dt < 0 || dt > 0.1)
            throw new IllegalArgumentException("Fuel frame duration must be in [0, 0.1] seconds");
        double windX = Dashboard.getNumber("Sim/Fuel/WindX MPS", 0);
        double windY = Dashboard.getNumber("Sim/Fuel/WindY MPS", 0);
        double windZ = Dashboard.getNumber("Sim/Fuel/WindZ MPS", 0);
        if (Double.isFinite(windX) && Double.isFinite(windY) && Double.isFinite(windZ))
            physics.setWind(new Translation3d(windX, windY, windZ));
        double rate = feedRate();
        if (rate == 0) feedProgress = 0;
        int steps = (int) Math.ceil(dt / FuelPhysics.MAX_STEP_SECONDS);
        for (int i = 0; i < steps; i++) {
            double step = dt / steps;
            feedProgress += rate * step;
            if (feedProgress >= 1) {
                launch();
                feedProgress -= 1;
            }
            physics.step(step);
        }
        publisher.set(physics.poses());
        Dashboard.putNumber("Sim/Fuel/Launched", physics.launched());
        Dashboard.putNumber("Sim/Fuel/Scored", physics.scored());
        Dashboard.putNumber("Sim/Fuel/Visible", physics.balls().size());
        Dashboard.putNumber("Sim/Fuel/FeedRate PerSecond", rate);
    }

    private double feedRate() {
        double wheel = flywheelRPM.getAsDouble();
        double measured = tunnelRPM.getAsDouble(), requested = tunnelRequestedRPM.getAsDouble();
        if (!enabled.getAsBoolean() || !Double.isFinite(wheel) || wheel < 300
                || !Double.isFinite(measured) || !Double.isFinite(requested)
                || measured <= 0 || requested <= 0) return 0;
        double surfaceSpeed = Math.min(measured, requested) * 2 * Math.PI * TUNNEL_ROLLER_RADIUS_METERS / 60;
        return Math.min(MAX_BALLS_PER_SECOND, surfaceSpeed / BALL_SPACING_METERS);
    }

    private void launch() {
        Pose2d pose = robotPose.get();
        ChassisVelocities speeds = robotVelocity.get();
        double rpm = flywheelRPM.getAsDouble();
        if (!Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                || !Double.isFinite(pose.getRotation().getRadians())
                || !Double.isFinite(speeds.vx) || !Double.isFinite(speeds.vy)
                || !Double.isFinite(speeds.omega) || !Double.isFinite(rpm)) return;
        double yaw = pose.getRotation().getRadians();
        Translation2d offset = new Translation2d(FuelShotConfig.RELEASE_FORWARD_METERS,
            FuelShotConfig.RELEASE_LEFT_METERS).rotateBy(pose.getRotation());
        Translation2d inherited = releaseVelocity(pose, speeds,
            FuelShotConfig.RELEASE_FORWARD_METERS, FuelShotConfig.RELEASE_LEFT_METERS);
        double surfaceSpeed = rpm * Math.PI * ShotModelConstants.FLYWHEEL_DIAMETER_METERS / 60;
        double exitSpeed = surfaceSpeed / 2 * FuelShotConfig.EXIT_SPEED_MULTIPLIER
            * LaunchSpeedTuning.DEFAULT_COEFFICIENT;
        double backspin = FuelShotConfig.BACKSPIN_MULTIPLIER * surfaceSpeed / (2 * FuelPhysics.RADIUS);
        double angle = Math.toRadians(ShotModelConstants.LAUNCH_ELEVATION_DEGREES
            + FuelShotConfig.LAUNCH_ANGLE_OFFSET_DEGREES);
        Translation3d velocity = new Translation3d(
            exitSpeed * Math.cos(angle) * Math.cos(yaw) + inherited.getX(),
            exitSpeed * Math.cos(angle) * Math.sin(yaw) + inherited.getY(), exitSpeed * Math.sin(angle));
        // Negative local Y is backspin: omega cross forward velocity points upward.
        Translation3d spin = new Translation3d(backspin * Math.sin(yaw), -backspin * Math.cos(yaw),
            speeds.omega);
        physics.launch(new Translation3d(pose.getX() + offset.getX(), pose.getY() + offset.getY(),
            ShotModelConstants.RELEASE_HEIGHT_METERS), velocity, spin);
        // Charge only launch-relative energy; inherited chassis motion isn't supplied by the wheel.
        removeFlywheelEnergy.accept((0.5 * FuelPhysics.MASS * exitSpeed * exitSpeed
            + 0.5 * FuelPhysics.INERTIA * backspin * backspin) / TRANSFER_EFFICIENCY);
    }

    /** v_release = v_chassis + omega cross r, transformed from robot to field coordinates. */
    public static Translation2d releaseVelocity(Pose2d pose, ChassisVelocities robotSpeeds,
            double forward, double left) {
        return new Translation2d(robotSpeeds.vx - robotSpeeds.omega * left,
            robotSpeeds.vy + robotSpeeds.omega * forward)
            .rotateBy(pose.getRotation());
    }

    @Override public void close() { publisher.close(); }
}
