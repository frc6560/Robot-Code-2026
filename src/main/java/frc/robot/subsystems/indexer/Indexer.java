package frc.robot.subsystems.indexer;

import org.wpilib.command2.SubsystemBase;
import frc.robot.utility.Dashboard;
import frc.robot.Constants.IndexerConstants;
import frc.robot.utility.shooting.FuelShotConfig;

public class Indexer extends SubsystemBase {
    private final IndexerIO io;
    private final IndexerIO.IndexerIOInputs inputs = new IndexerIO.IndexerIOInputs();
    private double nextTelemetry;
    private double floorTargetRPM = 0.0;
    private double tunnelTargetRPM = 0.0;

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        double now = org.wpilib.system.Timer.getTimestamp();
        if (org.wpilib.framework.RobotBase.isReal() && now < nextTelemetry) return;
        nextTelemetry = now + 0.5;
        Dashboard.putNumber("Indexer/FloorPositionRotations", inputs.floorPositionRotations);
        Dashboard.putNumber("Indexer/FloorMotorRPM", inputs.floorRPM * IndexerConstants.FLOOR_GEAR_RATIO);
        Dashboard.putNumber("Indexer/FloorMotorTargetRPM", floorTargetRPM * IndexerConstants.FLOOR_GEAR_RATIO);
        Dashboard.putNumber("Indexer/FloorVolts", inputs.floorAppliedVolts);
        Dashboard.putNumber("Indexer/FloorAmps", inputs.floorCurrentAmps);
        Dashboard.putNumber("Indexer/FloorSecondaryPositionRotations", inputs.floorSecondaryPositionRotations);
        Dashboard.putNumber("Indexer/FloorSecondaryMotorRPM", inputs.floorSecondaryRPM * IndexerConstants.FLOOR_GEAR_RATIO);
        Dashboard.putNumber("Indexer/FloorSecondaryMotorTargetRPM", floorTargetRPM * IndexerConstants.FLOOR_GEAR_RATIO);
        Dashboard.putNumber("Indexer/FloorSecondaryVolts", inputs.floorSecondaryAppliedVolts);
        Dashboard.putNumber("Indexer/FloorSecondaryAmps", inputs.floorSecondaryCurrentAmps);
        Dashboard.putNumber("Indexer/TunnelPositionRotations", inputs.tunnelPositionRotations);
        Dashboard.putNumber("Indexer/TunnelMotorRPM", inputs.tunnelRPM * IndexerConstants.TUNNEL_GEAR_RATIO);
        Dashboard.putNumber("Indexer/TunnelMotorTargetRPM", tunnelTargetRPM * IndexerConstants.TUNNEL_GEAR_RATIO);
        Dashboard.putNumber("Indexer/TunnelVolts", inputs.appliedVolts);
        Dashboard.putNumber("Indexer/TunnelStatorAmps", inputs.tunnelCurrentAmps);
    }

    public void setFloorRPM(double rpm) {
        floorTargetRPM = FuelShotConfig.FLOOR_ENABLED && Double.isFinite(rpm) ? rpm : 0.0;
        io.setFloorRPM(floorTargetRPM);
    }

    public void setTunnelRPM(double rpm) {
        tunnelTargetRPM = rpm;
        io.setTunnelRPM(rpm);
    }

    public void stop() {
        floorTargetRPM = 0.0;
        tunnelTargetRPM = 0.0;
        io.stop();
    }

    public boolean isTunnelReady() { return inputs.tunnelConnected && inputs.tunnelConfigured; }
    public double getTunnelRPM() { return inputs.tunnelRPM; }

    public double getFloorTargetRPM() {
        return floorTargetRPM;
    }

    public double getTunnelTargetRPM() {
        return tunnelTargetRPM;
    }
}
