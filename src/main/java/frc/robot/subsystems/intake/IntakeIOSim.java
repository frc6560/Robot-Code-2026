package frc.robot.subsystems.intake;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import frc.robot.Constants.IntakeConstants;

/** Simple rack simulation using motor-rotation units, plus separate intake rollers. */
public class IntakeIOSim implements IntakeIO {
    private final DCMotorSim deploySim = new DCMotorSim(
        Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX44(1), 0.01, 1.0),
        DCMotor.getKrakenX44(1));
    private final DCMotorSim leftRollerSim = createRollerSim();
    private final DCMotorSim rightRollerSim = createRollerSim();
    private double rollerRPM;
    private double target;
    private boolean closedLoop;
    private boolean coastMode;
    private double homingVolts = Double.NaN;
    /** Physical rack position minus encoder reading; the sim starts retracted, like the robot must. */
    private double encoderOffset;
    /** Extended hard stop measured on the robot (2026-12-12 log), just past the 2.3 target. */
    private static final double SIM_TRAVEL_ROTATIONS = 2.39;

    private static DCMotorSim createRollerSim() {
        return new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(
            DCMotor.getKrakenX60(1), 0.005, IntakeConstants.ROLLER_GEARING),
            DCMotor.getKrakenX60(1));
    }

    private double updateRoller(DCMotorSim sim) {
        double rps = (sim.getAngularVelocity() * 60.0 / (2.0 * Math.PI)) / 60.0;
        double volts = rollerRPM != 0.0 && !coastMode
            ? Math.clamp(IntakeConstants.ROLLER_kP * (rollerRPM / 60.0 - rps)
                + IntakeConstants.ROLLER_kV * IntakeConstants.ROLLER_GEARING * rollerRPM / 60.0,
                -12.0, 12.0) : 0.0;
        sim.setInputVoltage(volts);
        sim.update(0.02);
        return volts;
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        double physical = deploySim.getAngularPosition() / (2.0 * Math.PI);
        double volts = coastMode ? 0.0
            : Double.isFinite(homingVolts) ? homingVolts
            : closedLoop ? Math.clamp((target - (physical - encoderOffset)) * 4.0, -12.0, 12.0)
            : 0.0;
        deploySim.setInputVoltage(volts);
        deploySim.update(0.02);
        // Hard stops at both ends of the rack: the motor stalls there and draws high current.
        physical = deploySim.getAngularPosition() / (2.0 * Math.PI);
        boolean atWall = (physical <= 0.0 && volts < 0) || (physical >= SIM_TRAVEL_ROTATIONS && volts > 0);
        if (physical <= 0.0 || physical >= SIM_TRAVEL_ROTATIONS) {
            deploySim.setState(Math.clamp(physical, 0.0, SIM_TRAVEL_ROTATIONS) * 2.0 * Math.PI, 0.0);
        }
        inputs.deployConnected = true;
        inputs.configured = true;
        inputs.deployHomed = true; // Starts retracted, like the hardware-test startup assumption.
        inputs.deployPositionRotations = deploySim.getAngularPosition() / (2.0 * Math.PI) - encoderOffset;
        inputs.deployTargetRPS = Double.NaN; // This simulation drives rack voltage without a velocity profile.
        inputs.leftRollerPositionRotations = (leftRollerSim.getAngularPosition() / (2.0 * Math.PI));
        inputs.rightRollerPositionRotations = (rightRollerSim.getAngularPosition() / (2.0 * Math.PI));
        inputs.deployVelocityRPS = (deploySim.getAngularVelocity() * 60.0 / (2.0 * Math.PI)) / 60.0;
        inputs.deployAppliedVolts = volts;
        inputs.deployCurrentAmps = Math.abs(deploySim.getCurrentDraw());
        // The Talon caps stator current at its limit; at a hard stop it sits right at that cap.
        inputs.deployStatorCurrentAmps = atWall ? IntakeConstants.DEPLOY_STATOR_CURRENT_LIMIT
            : Math.min(inputs.deployCurrentAmps, IntakeConstants.DEPLOY_STATOR_CURRENT_LIMIT);
        inputs.deployCurrentFresh = true;
        inputs.rollerConnected = true;
        inputs.rollerConfigured = true;
        // Feedback is in each motor's configured positive direction, like real IO.
        inputs.rollerAppliedVolts = updateRoller(leftRollerSim);
        inputs.rightRollerAppliedVolts = updateRoller(rightRollerSim);
        inputs.rollerVelocityRPS = (leftRollerSim.getAngularVelocity() * 60.0 / (2.0 * Math.PI)) / 60.0;
        inputs.rightRollerVelocityRPS = (rightRollerSim.getAngularVelocity() * 60.0 / (2.0 * Math.PI)) / 60.0;
        inputs.leftRollerSupplyAmps = Math.abs(leftRollerSim.getCurrentDraw());
        inputs.rightRollerSupplyAmps = Math.abs(rightRollerSim.getCurrentDraw());
    }

    @Override
    public void setDeployPosition(double rotations) {
        target = Math.clamp(rotations, IntakeConstants.RETRACTED_POSITION_ROTATIONS,
            IntakeConstants.EXTENDED_POSITION_ROTATIONS);
        closedLoop = true;
        homingVolts = Double.NaN;
    }

    @Override public void setDeployVoltage(double volts) {
        homingVolts = volts;
        closedLoop = false;
    }

    @Override public void setDeployEncoderPosition(double rotations) {
        encoderOffset = deploySim.getAngularPosition() / (2.0 * Math.PI) - rotations;
    }

    @Override
    public void setRollerRPM(double rpm) { rollerRPM = rpm; }

    @Override public void stopDeploy() {
        closedLoop = false;
        homingVolts = Double.NaN;
        deploySim.setInputVoltage(0.0);
    }

    @Override
    public void stop() {
        closedLoop = false;
        homingVolts = Double.NaN;
        rollerRPM = 0.0;
        deploySim.setInputVoltage(0.0);
        leftRollerSim.setInputVoltage(0.0);
        rightRollerSim.setInputVoltage(0.0);
    }

    @Override
    public void setCoastMode(boolean coast) { coastMode = coast; }
}
