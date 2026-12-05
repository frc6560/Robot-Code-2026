package frc.robot.subsystems.intake;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import frc.robot.utility.Dashboard;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

/** Rack requests with sustained-current physical endpoint stops and requested rollers. */
public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();
    private boolean pitCoastMode;
    private double target = IntakeConstants.RETRACTED_POSITION_ROTATIONS;
    private double requestedDeployTarget = IntakeConstants.RETRACTED_POSITION_ROTATIONS;
    private boolean rackRequested;
    private double nextTelemetry;
    private boolean rollerRequested;
    private java.util.function.BooleanSupplier teleopRollerRequest;
    private java.util.function.BooleanSupplier teleopOuttakeRequest = () -> false;
    private double rollerTargetRPM;
    private int deploySpikeCount;
    private boolean extensionLimitReached;
    private boolean forceRetractRequested, retractionLimitReached;
    private boolean forceExtendRequested;
    private double highCurrentSince = Double.NaN;

    public enum State {
        RETRACTED_STOPPED, EXTENDED_STOPPED, EXTENDED_SPINNING, EXTENDED_OUTTAKING
    }

    public Intake(IntakeIO io) { this.io = io; }

    /** Select a rack endpoint; periodic retains the request until the next selection. */
    public void requestRackRetracted() {
        stopRollers();
        resetExtensionLimit();
        requestedDeployTarget = IntakeConstants.RETRACTED_POSITION_ROTATIONS;
        rackRequested = true;
    }

    public void requestRackExtended() {
        stopRollers();
        resetExtensionLimit();
        requestedDeployTarget = IntakeConstants.EXTENDED_POSITION_ROTATIONS;
        rackRequested = true;
    }

    /** Teleop rollers follow the physical trigger independently of rack commands. */
    public void setTeleopRollerRequest(java.util.function.BooleanSupplier request) {
        teleopRollerRequest = request;
    }

    public void setTeleopOuttakeRequest(java.util.function.BooleanSupplier request) {
        teleopOuttakeRequest = request;
    }

    public void setRollersRequested(boolean requested) {
        rollerRequested = requested;
        if (!requested) stopRollers();
    }

    public void requestForceRetracted() {
        requestRackRetracted();
        forceRetractRequested = true;
    }

    public boolean isRetractionLimitReached() { return retractionLimitReached; }

    public void requestForceExtended() {
        requestRackExtended();
        forceExtendRequested = true;
    }

    /** Driver confirms the physical endpoint without changing the encoder reference. */
    public void confirmFullyExtended() {
        if (!RobotState.isTeleopEnabled() || pitCoastMode || !isReady()) return;
        requestedDeployTarget = target = IntakeConstants.EXTENDED_POSITION_ROTATIONS;
        rackRequested = true;
        forceExtendRequested = forceRetractRequested = retractionLimitReached = false;
        extensionLimitReached = true;
        highCurrentSince = Double.NaN;
        io.setExtensionLimitReached(true);
        io.stopDeploy();
    }

    private void stopRollers() {
        rollerRequested = false;
        rollerTargetRPM = 0.0;
        io.setRollerRPM(0.0);
    }

    private void resetExtensionLimit() {
        deploySpikeCount = 0;
        extensionLimitReached = false;
        forceExtendRequested = forceRetractRequested = retractionLimitReached = false;
        highCurrentSince = Double.NaN;
        io.setExtensionLimitReached(false);
    }

    /** End of auto/pit mode: stop both mechanisms and clear persistent requests. */
    public void stop() {
        rackRequested = false;
        stopRollers();
        resetExtensionLimit();
        io.stop();
    }

    public boolean isExtensionLimitReached() { return extensionLimitReached; }
    public int getDeploySpikeCount() { return deploySpikeCount; }

    private void updateExtensionLimit(double now) {
        if (!rackRequested || (!forceRetractRequested
                && requestedDeployTarget != IntakeConstants.EXTENDED_POSITION_ROTATIONS)
                || !isReady() || !inputs.deployCurrentFresh
                || !Double.isFinite(inputs.deployStatorCurrentAmps)) {
            highCurrentSince = Double.NaN;
            return;
        }
        double amps = Math.abs(inputs.deployStatorCurrentAmps);
        if (amps <= IntakeConstants.DEPLOY_SPIKE_AMPS) highCurrentSince = Double.NaN;
        else {
            if (!Double.isFinite(highCurrentSince)) highCurrentSince = now;
            if (now - highCurrentSince >= IntakeConstants.DEPLOY_SPIKE_SECONDS - 1e-9) {
                deploySpikeCount++;
                highCurrentSince = Double.NaN;
                if (forceRetractRequested) {
                    retractionLimitReached = true;
                    io.finishForceRetract();
                } else extensionLimitReached = true;
            }
        }
    }

    // Legacy intake/shot callers do not override the driver's rack selection.
    public boolean isActive() { return rollerTargetRPM != 0.0; }

    public State getState() {
        if (rollerTargetRPM < 0) return State.EXTENDED_OUTTAKING;
        return target > IntakeConstants.RETRACTED_POSITION_ROTATIONS
            ? isActive() ? State.EXTENDED_SPINNING : State.EXTENDED_STOPPED
            : State.RETRACTED_STOPPED;
    }

    public boolean isReady() {
        return inputs.configured && inputs.deployConnected && inputs.deployHomed;
    }

    public boolean atDeployTarget() {
        if (forceRetractRequested) return isReady() && retractionLimitReached;
        if (forceExtendRequested) return isReady() && extensionLimitReached;
        return isReady() && (target == IntakeConstants.EXTENDED_POSITION_ROTATIONS
            ? extensionLimitReached : retractionLimitReached);
    }

    public void setPitCoastMode(boolean enabled) {
        pitCoastMode = enabled;
        stop();
        io.setCoastMode(enabled);
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        boolean enabled = RobotState.isEnabled();
        if (!enabled) {
            rackRequested = false;
            rollerRequested = false;
            resetExtensionLimit();
        }
        double extensionNow = Timer.getTimestamp();
        if (enabled && !pitCoastMode && !extensionLimitReached && !retractionLimitReached)
            updateExtensionLimit(extensionNow);
        io.setExtensionLimitReached(extensionLimitReached);
        target = enabled
            ? requestedDeployTarget
            : IntakeConstants.RETRACTED_POSITION_ROTATIONS;
        if (enabled && !pitCoastMode && rackRequested && isReady()) {
            if (retractionLimitReached || extensionLimitReached)
                io.stopDeploy();
            else if (forceRetractRequested) io.forceRetract();
            else if (forceExtendRequested) io.forceExtend();
            else io.setDeployPosition(target);
        } else {
            io.stopDeploy();
        }
        if (RobotState.isTeleopEnabled() && teleopRollerRequest != null)
            rollerRequested = teleopRollerRequest.getAsBoolean();
        boolean outtaking = RobotState.isTeleopEnabled() && teleopOuttakeRequest.getAsBoolean();
        boolean rollerPermitted = enabled && !pitCoastMode && (rollerRequested || outtaking);
        rollerTargetRPM = rollerPermitted ? (outtaking ? -IntakeConstants.ROLLER_RPM : IntakeConstants.ROLLER_RPM) : 0.0;
        io.setRollerRPM(rollerTargetRPM);
        if (org.wpilib.framework.RobotBase.isReal() && extensionNow < nextTelemetry) return;
        nextTelemetry = extensionNow + 0.5;
        Dashboard.putNumber("Intake/DeployPositionRotations", inputs.deployPositionRotations);
        Dashboard.putNumber("Intake/DeployRPM", inputs.deployVelocityRPS * 60.0);
        Dashboard.putNumber("Intake/DeployTargetRPM", inputs.deployTargetRPS * 60.0);
        Dashboard.putNumber("Intake/DeployTargetRotations", target);
        Dashboard.putNumber("Intake/DeployAppliedVolts", inputs.deployAppliedVolts);
        Dashboard.putNumber("Intake/DeployCurrentAmps", inputs.deployCurrentAmps);
        Dashboard.putNumber("Intake/DeployStatorAmps", inputs.deployStatorCurrentAmps);
        Dashboard.putNumber("Intake/LeftRollerPositionRotations", inputs.leftRollerPositionRotations);
        Dashboard.putNumber("Intake/LeftRollerMotorRPM", inputs.rollerVelocityRPS * 60.0 * IntakeConstants.ROLLER_GEARING);
        Dashboard.putNumber("Intake/LeftRollerMotorTargetRPM", rollerTargetRPM * IntakeConstants.ROLLER_GEARING);
        Dashboard.putNumber("Intake/LeftRollerVolts", inputs.rollerAppliedVolts);
        Dashboard.putNumber("Intake/LeftRollerSupplyAmps", inputs.leftRollerSupplyAmps);
        Dashboard.putNumber("Intake/RightRollerPositionRotations", inputs.rightRollerPositionRotations);
        Dashboard.putNumber("Intake/RightRollerMotorRPM", inputs.rightRollerVelocityRPS * 60.0 * IntakeConstants.ROLLER_GEARING);
        Dashboard.putNumber("Intake/RightRollerMotorTargetRPM", rollerTargetRPM * IntakeConstants.ROLLER_GEARING);
        Dashboard.putNumber("Intake/RightRollerVolts", inputs.rightRollerAppliedVolts);
        Dashboard.putNumber("Intake/RightRollerSupplyAmps", inputs.rightRollerSupplyAmps);
    }
}
