package frc.robot.subsystems.shooter;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSim implements ShooterIO {
    private final FlywheelSim flywheelSim;

    private double appliedVolts = 0.0;
    private double positionRotations = 0.0;

    public ShooterIOSim() {
        // FLYWHEEL_GEARBOX already carries the reduction, so the plant is built at 1:1.
        flywheelSim = new FlywheelSim(
            Models.flywheelFromPhysicalConstants(
                ShooterConstants.FLYWHEEL_GEARBOX,
                ShooterConstants.FLYWHEEL_MOI,
                1.0
            ),
            ShooterConstants.FLYWHEEL_GEARBOX
        );
    }

    /** A launched ball draws translation/spin energy from the actual simulated wheel. */
    public void removeEnergy(double joules) {
        if (!Double.isFinite(joules) || joules < 0)
            throw new IllegalArgumentException("Shot energy must be finite and nonnegative");
        double speed = flywheelSim.getAngularVelocity();
        double remaining = Math.max(0, speed * speed - 2 * joules / ShooterConstants.FLYWHEEL_MOI);
        flywheelSim.setAngularVelocity(Math.copySign(Math.sqrt(remaining), speed));
    }

    /** Immediate plant state, including any ball strike since the last subsystem input sample. */
    public double getRPM() {
        return flywheelSim.getAngularVelocity() * 60.0 / (2.0 * Math.PI);
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        flywheelSim.setInputVoltage(appliedVolts);
        flywheelSim.update(0.02);

        double velocityRadsPerSec = flywheelSim.getAngularVelocity();
        double motorRPS = velocityRadsPerSec / (2.0 * Math.PI) / ShooterConstants.FLYWHEEL_GEAR_RATIO;
        positionRotations += motorRPS * 0.02;
        double currentPerMotor =
            Math.abs(flywheelSim.getCurrentDraw()) / ShooterConstants.FLYWHEEL_MOTOR_COUNT;

        inputs.supplyVoltage = RobotController.getBatteryVoltage();
        inputs.leaderConnected = true;
        inputs.followerConnected = true;
        inputs.velocityRadsPerSec = velocityRadsPerSec;

        inputs.leaderPositionRotations = positionRotations;
        inputs.leaderVelocityRPS = motorRPS;
        inputs.leaderAppliedVolts = appliedVolts;
        inputs.leaderCurrentAmps = currentPerMotor;
        inputs.leaderTempCelsius = 25.0;

        inputs.followerPositionRotations = positionRotations;
        inputs.followerVelocityRPS = motorRPS;
        inputs.followerAppliedVolts = appliedVolts;
        inputs.followerCurrentAmps = currentPerMotor;
        inputs.followerTempCelsius = 25.0;
    }

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
        double velocity = flywheelSim.getAngularVelocity();
        double backEmf = velocity / ShooterConstants.FLYWHEEL_GEARBOX.Kv;
        double volts = switch (outputs.mode) {
            case VELOCITY -> {
                double errorMotorRPS = (outputs.velocityRadsPerSec - velocity)
                    / (2.0 * Math.PI) / ShooterConstants.FLYWHEEL_GEAR_RATIO;
                yield outputs.feedforwardVolts + outputs.kP * errorMotorRPS;
            }
            case VOLTAGE -> outputs.voltage;
            // Coast is an open circuit: no current, so match back-EMF instead of shorting at 0 V.
            case COAST -> backEmf;
        };

        // Mirror the Talon's stator limit so the sim can't spin up faster than the real thing.
        double currentHeadroom = ShooterConstants.FLYWHEEL_STATOR_CURRENT_LIMIT
            * ShooterConstants.FLYWHEEL_MOTOR_COUNT * ShooterConstants.FLYWHEEL_GEARBOX.R;
        volts = Math.clamp(volts, backEmf - currentHeadroom, backEmf + currentHeadroom);
        appliedVolts = Math.clamp(volts, -12.0, 12.0);
    }
}
