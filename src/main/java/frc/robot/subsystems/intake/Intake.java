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
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.util.Color8Bit;

/** Rack position requests on the motor encoder, plus requested rollers. */
public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIO.IntakeIOInputs inputs = new IntakeIO.IntakeIOInputs();
    private boolean pitCoastMode;
    private double target = IntakeConstants.RETRACTED_POSITION_ROTATIONS;
    private boolean rackExtendedRequested;
    private boolean rackRequested;
    private double nextTelemetry;
    private boolean rollerRequested;
    private java.util.function.BooleanSupplier teleopRollerRequest;
    private java.util.function.BooleanSupplier teleopOuttakeRequest = () -> false;
    private double rollerTargetRPM; 

    /**
     * Whether the encoder zero can be trusted. The robot boots fully retracted (encoder 0) and
     * extends go straight to EXTENDED_POSITION_ROTATIONS, the travel measured on the robot.
     */
    public enum HomingState {
        /** Encoder zero from the retracted boot; extends and retracts are position moves. */
        READY,
        /** Motor rebooted, so the encoder no longer matches the rack. Power-cycle with the intake retracted. */
        FAULT
    }
    private HomingState state = HomingState.READY;


    public enum State {
        RETRACTED_STOPPED, EXTENDED_STOPPED, EXTENDED_SPINNING, EXTENDED_OUTTAKING
    }

    // Side view for the sim GUI / AdvantageScope ("Intake/Mechanism"): the rack is a bar that
    // grows with the encoder reading. Color = HomingState: green ready, red fault. The thin
    // white tick marks the extended target.
    private static final double VIEW_UNITS_PER_ROTATION = 0.1;
    private final Mechanism2d mechanism = new Mechanism2d(1.6, 0.6);
    private final MechanismLigament2d rackBar;

    public Intake(IntakeIO io) {
        this.io = io;
        mechanism.getRoot("robot", 0.05, 0.25)
            .append(new MechanismLigament2d("frame", 0.45, 0, 14, new Color8Bit(90, 90, 100)));
        rackBar = mechanism.getRoot("rack", 0.5, 0.25)
            .append(new MechanismLigament2d("rack", 0.0, 0, 8, new Color8Bit(150, 150, 150)));
        mechanism.getRoot("extendedMark",
                0.5 + IntakeConstants.EXTENDED_POSITION_ROTATIONS * VIEW_UNITS_PER_ROTATION, 0.15)
            .append(new MechanismLigament2d("mark", 0.2, 90, 2, new Color8Bit(255, 255, 255)));
        Dashboard.putData("Intake/Mechanism", mechanism);
    }

    private void updateMechanismView() {
        rackBar.setLength(Math.max(0.0, inputs.deployPositionRotations) * VIEW_UNITS_PER_ROTATION);
        rackBar.setColor(switch (state) {
            case READY -> new Color8Bit(40, 170, 80);
            case FAULT -> new Color8Bit(210, 40, 40);
        });
    }

    /** Select a rack endpoint; periodic retains the request until the next selection. */
    public void requestRackRetracted() {
        stopRollers();
        rackExtendedRequested = false;
        rackRequested = true;
    }

    public void requestRackExtended() {
        stopRollers();
        rackExtendedRequested = true;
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


    private void stopRollers() {
        rollerRequested = false;
        rollerTargetRPM = 0.0;
        io.setRollerRPM(0.0);
    }

    /** End of auto/pit mode: stop both mechanisms and clear persistent requests. */
    public void stop() {
        rackRequested = false;
        stopRollers();
        io.stop();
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

    public HomingState getHomingState() { return state; }

    public boolean atDeployTarget() {
        return isReady() && Math.abs(inputs.deployPositionRotations - target)
            <= IntakeConstants.DEPLOY_POSITION_TOLERANCE_ROTATIONS;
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
        }
        double extensionNow = Timer.getTimestamp();
        state = inputs.deployHomed ? HomingState.READY : HomingState.FAULT;
        target = enabled && rackExtendedRequested
            ? IntakeConstants.EXTENDED_POSITION_ROTATIONS
            : IntakeConstants.RETRACTED_POSITION_ROTATIONS;
        if (enabled && !pitCoastMode && rackRequested && isReady()) {
            io.setDeployPosition(target);
        } else {
            io.stopDeploy();
        }
        if (RobotState.isTeleopEnabled() && teleopRollerRequest != null)
            rollerRequested = teleopRollerRequest.getAsBoolean();
        boolean outtaking = RobotState.isTeleopEnabled() && teleopOuttakeRequest.getAsBoolean();
        boolean rollerPermitted = enabled && !pitCoastMode && (rollerRequested || outtaking);
        rollerTargetRPM = rollerPermitted ? (outtaking ? -IntakeConstants.ROLLER_RPM : IntakeConstants.ROLLER_RPM) : 0.0;
        io.setRollerRPM(rollerTargetRPM);
        updateMechanismView();
        if (org.wpilib.framework.RobotBase.isReal() && extensionNow < nextTelemetry) return;
        nextTelemetry = extensionNow + 0.5;
        Dashboard.putString("Intake/HomingState", state.name());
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
