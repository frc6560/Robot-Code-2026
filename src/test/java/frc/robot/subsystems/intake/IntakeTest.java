package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import org.junit.jupiter.api.*;

class IntakeTest {
    private static class FakeIO implements IntakeIO {
        double target;
        double roller;
        boolean stopped;
        int positionRequests;
        boolean ready = true;
        boolean configured = true;
        boolean homed = true;
        boolean rollersConnected = true;
        boolean rollersConfigured = true;
        double position, stator, velocity;
        double statorLimit = IntakeConstants.DEPLOY_STATOR_CURRENT_LIMIT;
        boolean currentLimitOK = true;
        boolean currentFresh = true;
        int deployStops;
        double homingVolts = Double.NaN;
        int voltageRequests, encoderSets;
        @Override public void updateInputs(IntakeIOInputs inputs) {
            inputs.deployPositionRotations = position;
            inputs.deployVelocityRPS = velocity;
            inputs.deployStatorCurrentAmps = stator;
            inputs.deployCurrentFresh = currentFresh;
            inputs.deployStatorLimitAmps = statorLimit;
            inputs.deployCurrentLimitOK = currentLimitOK;
            inputs.deployConnected = ready;
            inputs.configured = ready && configured;
            inputs.deployHomed = homed; // like the TalonFX: only a motor reboot loses the zero
            inputs.rollerConnected = rollersConnected;
            inputs.rollerConfigured = rollersConfigured;
        }
        @Override public void setDeployPosition(double position) {
            target = position;
            stopped = false;
            positionRequests++;
        }
        @Override public void setDeployVoltage(double volts) {
            homingVolts = volts;
            stopped = false;
            voltageRequests++;
        }
        @Override public void setDeployEncoderPosition(double rotations) { position = rotations; homed = true; encoderSets++; }
        @Override public void setRollerRPM(double rpm) { roller = rpm; }
        @Override public void stopDeploy() { stopped = true; homingVolts = Double.NaN; deployStops++; }
        @Override public void stop() { stopped = true; roller = 0.0; }
    }
    private FakeIO io;
    private Intake intake;

    @BeforeEach void setup() {
        assertTrue(HAL.initialize()); org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting();
        SimHooks.pauseTiming();
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        io = new FakeIO();
        intake = new Intake(io);
    }

    @AfterEach void cleanup() {
        CommandScheduler.getInstance().unregisterSubsystem(intake);
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private void teleop(boolean enabled) {
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        intake.periodic();
    }

    @Test void enablingNeverEnergizesRackOrRollersWithoutExtension() {
        teleop(true);
        SimHooks.stepTiming(20.0);
        intake.periodic();
        assertTrue(io.stopped);
        assertEquals(0, io.positionRequests);
        assertEquals(0, io.roller);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        intake.periodic();
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.UTILITY);
        DriverStationSim.notifyNewData();
        intake.periodic();
        assertEquals(0, io.positionRequests);
        assertTrue(io.stopped);
    }

    @Test void extendedRackCannotStartRollersWithoutHeldTriggerAndReleaseStopsImmediately() {
        teleop(true);
        intake.requestRackExtended();
        io.position = IntakeConstants.EXTENDED_POSITION_ROTATIONS;
        intake.periodic();
        SimHooks.stepTiming(1);
        intake.periodic();
        assertEquals(0, io.roller);
        intake.setRollersRequested(true);
        intake.periodic();
        SimHooks.stepTiming(IntakeConstants.ROLLER_EXTENSION_SETTLE_SECONDS + 0.01);
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        intake.setRollersRequested(false);
        assertEquals(0, io.roller);
        intake.periodic();
        SimHooks.stepTiming(1);
        intake.periodic();
        assertEquals(0, io.roller);
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target);
    }

    @Test void rackSelectionsHoldAndRollersIgnoreEncoderExtension() {
        teleop(true);
        intake.requestRackExtended();
        intake.setRollersRequested(true);
        intake.periodic();
        assertFalse(io.stopped);
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target);
        SimHooks.stepTiming(20.0);
        intake.periodic();
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target);
        assertEquals(Intake.State.EXTENDED_SPINNING, intake.getState());
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        io.position = IntakeConstants.EXTENDED_POSITION_ROTATIONS * 0.4;
        io.velocity = 2.0;
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        SimHooks.stepTiming(IntakeConstants.ROLLER_EXTENSION_SETTLE_SECONDS + 0.01);
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        assertEquals(Intake.State.EXTENDED_SPINNING, intake.getState());
        intake.requestRackRetracted();
        assertEquals(0, io.roller); // Stop immediately, before the next periodic cycle.
        intake.periodic();
        assertEquals(IntakeConstants.RETRACTED_POSITION_ROTATIONS, io.target);
        assertFalse(io.stopped);
        assertEquals(0, io.roller);
    }

    @Test void rollersIgnoreAllRackAndRollerReadinessGatesWhileTriggerIsHeld() {
        teleop(true);
        boolean[] held = {true};
        intake.setTeleopRollerRequest(() -> held[0]);
        io.ready = io.configured = io.homed = false;
        io.rollersConnected = io.rollersConfigured = false;
        io.currentLimitOK = false;
        io.statorLimit = 60;
        io.position = Double.NaN;
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        intake.requestRackRetracted();
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        held[0] = false;
        intake.periodic();
        assertEquals(0, io.roller);
        held[0] = true;
        intake.periodic();
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller);
        teleop(false);
        assertEquals(0, io.roller);
    }

    @Test void disablingClearsRequestAndReenableRequiresNewSelection() {
        teleop(true);
        intake.requestRackExtended();
        intake.setRollersRequested(true);
        intake.periodic();
        teleop(false);
        assertTrue(io.stopped);
        assertEquals(0.0, io.roller);
        int requestsBeforeReenable = io.positionRequests;
        teleop(true);
        assertTrue(io.stopped);
        assertEquals(requestsBeforeReenable, io.positionRequests);
        intake.requestRackRetracted();
        intake.periodic();
        assertFalse(io.stopped);
        assertEquals(IntakeConstants.RETRACTED_POSITION_ROTATIONS, io.target);
    }

    @Test void configurationHomingAndConnectionFaultsBlockRequestedMotion() {
        teleop(true);
        intake.requestRackExtended();
        intake.setRollersRequested(true);
        io.configured = false;
        intake.periodic();
        assertTrue(io.stopped);
        io.configured = true;
        int requestsBeforeReboot = io.positionRequests;
        io.homed = false; // motor rebooted: no trusted zero, so no position moves
        intake.periodic();
        assertEquals(Intake.HomingState.FAULT, intake.getHomingState());
        assertTrue(io.stopped);
        assertEquals(requestsBeforeReboot, io.positionRequests);
        io.homed = true;
        io.positionRequests = 0;
        io.ready = false;
        intake.periodic();
        assertTrue(io.stopped);
        assertEquals(0, io.positionRequests);
        io.ready = true;
        intake.periodic();
        assertFalse(io.stopped);
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target);
    }

    @Test void pitCoastClearsRackRequestAndStopsRollers() {
        teleop(true);
        intake.requestRackExtended();
        intake.setRollersRequested(true);
        intake.periodic();
        intake.setPitCoastMode(true);
        intake.periodic();
        assertTrue(io.stopped);
        assertEquals(0.0, io.roller);
        intake.setPitCoastMode(false);
        intake.periodic();
        assertTrue(io.stopped);
        assertEquals(0, io.roller);
        intake.requestRackRetracted();
        intake.periodic();
        assertFalse(io.stopped);
    }


    @Test void sustainedLowSpeedAndHighCurrentDoNotCancelRackRequest() {
        teleop(true);
        intake.requestRackExtended();
        intake.setRollersRequested(true);
        io.stator = IntakeConstants.DEPLOY_STATOR_CURRENT_LIMIT;
        intake.periodic();
        SimHooks.stepTiming(2.0); intake.periodic();
        assertFalse(io.stopped);
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target);
        assertEquals(IntakeConstants.ROLLER_RPM, io.roller); // No encoder extension gate.
        intake.requestRackRetracted(); intake.periodic();
        assertFalse(io.stopped);
        assertEquals(IntakeConstants.RETRACTED_POSITION_ROTATIONS, io.target);
    }

    @Test void atDeployTargetFollowsTheMotorEncoderWithinTolerance() {
        teleop(true);
        intake.requestRackExtended();
        io.position = IntakeConstants.EXTENDED_POSITION_ROTATIONS / 2.0;
        intake.periodic();
        assertFalse(intake.atDeployTarget());
        io.position = IntakeConstants.EXTENDED_POSITION_ROTATIONS
            - IntakeConstants.DEPLOY_POSITION_TOLERANCE_ROTATIONS / 2.0;
        intake.periodic();
        assertTrue(intake.atDeployTarget());
        io.homed = false;
        intake.periodic();
        assertFalse(intake.atDeployTarget()); // No trusted zero, no arrival.
    }

    @Test void nothingMovesOnEnableUntilTheDriverExtends() {
        teleop(true);
        for (int i = 0; i < 100; i++) { SimHooks.stepTiming(0.02); intake.periodic(); }
        assertEquals(Intake.HomingState.READY, intake.getHomingState());
        assertEquals(0, io.voltageRequests);
        assertEquals(0, io.positionRequests);
        assertTrue(io.stopped);
    }

    @Test void firstExtendGoesStraightToTheMeasuredConstant() {
        teleop(true);
        intake.requestRackExtended();
        intake.periodic();
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target, 1e-9);
        assertFalse(io.stopped);
        assertEquals(0, io.voltageRequests, "no drive-to-hard-stop routine");
        assertEquals(0, io.encoderSets, "the boot zero is kept");
        intake.requestRackRetracted();
        intake.periodic();
        assertEquals(IntakeConstants.RETRACTED_POSITION_ROTATIONS, io.target, 1e-9);
        intake.requestRackExtended();
        intake.periodic();
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target, 1e-9);
    }

    @Test void hardStopStallDoesNotChangeTheTarget() {
        teleop(true);
        intake.requestRackExtended();
        intake.periodic();
        io.position = 1.0; // stalled short of the target
        io.stator = IntakeConstants.HOMING_STALL_AMPS + 5;
        io.velocity = 0;
        for (int i = 0; i < 50; i++) { SimHooks.stepTiming(0.02); intake.periodic(); }
        assertEquals(IntakeConstants.EXTENDED_POSITION_ROTATIONS, io.target, 1e-9);
        assertFalse(io.stopped);
        assertEquals(0, io.voltageRequests);
    }

    @Test void motorRebootIsAFaultAndStopsTheRack() {
        teleop(true);
        intake.requestRackExtended();
        intake.periodic();
        io.homed = false; // motor rebooted: encoder no longer matches the rack
        int requests = io.positionRequests;
        intake.periodic();
        assertEquals(Intake.HomingState.FAULT, intake.getHomingState());
        assertTrue(io.stopped);
        intake.requestRackRetracted();
        intake.periodic();
        assertTrue(io.stopped, "cannot move by position without a reference");
        assertEquals(requests, io.positionRequests);
        assertEquals(0, io.voltageRequests);
        assertEquals(0, io.encoderSets);
    }
}
