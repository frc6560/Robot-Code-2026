package frc.robot.subsystems.indexer;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.MathUtil;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.simulation.DCMotorSim;
import frc.robot.Constants.IndexerConstants;

/** Independent floor and tunnel velocity loops, using mechanism-side RPM like the real IO. */
public class IndexerIOSim implements IndexerIO {
    private final DCMotorSim floor = createMotor(IndexerConstants.FLOOR_GEAR_RATIO);
    private final DCMotorSim floorSecondary = createMotor(IndexerConstants.FLOOR_GEAR_RATIO);
    private final DCMotorSim tunnel = createMotor(IndexerConstants.TUNNEL_GEAR_RATIO);
    private double floorRPM = 0.0;
    private double tunnelRPM = 0.0;

    private static DCMotorSim createMotor(double reduction) {
        return new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(
            DCMotor.getKrakenX60(1), 0.001, reduction), DCMotor.getKrakenX60(1));
    }

    private static double updateMotor(DCMotorSim motor, double rpm, double reduction) {
        double volts = RobotState.isDisabled() || rpm == 0.0 ? 0.0 : Math.clamp(
            IndexerConstants.MOTOR_KV * reduction * rpm / 60.0
                + IndexerConstants.VELOCITY_KP * (rpm - (motor.getAngularVelocity() * 60.0 / (2.0 * Math.PI))) / 60.0,
            -12.0, 12.0);
        motor.setInputVoltage(volts);
        motor.update(0.02);
        return volts;
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        inputs.floorAppliedVolts = updateMotor(floor, floorRPM, IndexerConstants.FLOOR_GEAR_RATIO);
        inputs.floorSecondaryAppliedVolts = updateMotor(floorSecondary, floorRPM, IndexerConstants.FLOOR_GEAR_RATIO);
        inputs.floorSecondaryRPM = (floorSecondary.getAngularVelocity() * 60.0 / (2.0 * Math.PI));
        inputs.floorSecondaryCurrentAmps = Math.abs(floorSecondary.getCurrentDraw());
        inputs.floorSecondaryConnected = true;
        inputs.appliedVolts = updateMotor(tunnel, tunnelRPM, IndexerConstants.TUNNEL_GEAR_RATIO);
        inputs.floorPositionRotations = floor.getAngularPosition();
        inputs.floorSecondaryPositionRotations = floorSecondary.getAngularPosition();
        inputs.tunnelPositionRotations = tunnel.getAngularPosition();
        inputs.floorRPM = (floor.getAngularVelocity() * 60.0 / (2.0 * Math.PI));
        inputs.tunnelConnected = true;
        inputs.tunnelConfigured = true;
        inputs.tunnelRPM = (tunnel.getAngularVelocity() * 60.0 / (2.0 * Math.PI));
        inputs.tunnelCurrentAmps = Math.abs(tunnel.getCurrentDraw());
        inputs.floorCurrentAmps = Math.abs(floor.getCurrentDraw());
        inputs.floorConnected = true;
    }

    @Override
    public void setFloorRPM(double rpm) {
        floorRPM = rpm;
    }

    @Override
    public void setTunnelRPM(double rpm) {
        tunnelRPM = rpm;
    }

    @Override
    public void stop() {
        floorRPM = 0.0;
        tunnelRPM = 0.0;
    }
}
