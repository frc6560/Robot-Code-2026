package frc.robot.subsystems.swervedrive;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import swervelib.commands2.SwerveParser;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** Retains YAGSL configuration while using rotor feedback without Phoenix Pro fusion. */
final class RotorFeedbackSwerveParser extends SwerveParser {
    private RotorFeedbackSwerveParser() {}

    static SwerveDrive createWithRotorFeedback(SwerveDriveConfig config) {
        if (config.useExternalFeedbackSensor()) {
            throw new IllegalArgumentException("Rotor feedback must be selected before creating swerve hardware");
        }
        var hardware = buildSwerveDrive(config,
            () -> new SmartMotorControllerConfig(config.getSubsystem()));
        var modules = config.getModules();
        for (int i = 0; i < modules.length; i++) {
            var devices = hardware.modules()[i];
            var json = moduleJsons[i];
            if (!(devices.absoluteEncoder() instanceof CANcoder encoder)
                || !(devices.azimuth() instanceof TalonFX motor)) {
                throw new IllegalStateException("Expected Talon FX and CANcoder for " + modules[i].getName());
            }

            if (!(modules[i].getAzimuthMotorController() instanceof TalonFXWrapper steering)) {
                throw new IllegalStateException("Expected Talon FX steering adapter for " + modules[i].getName());
            }
            requireOK(steering.forceConfigApply(), "apply rotor-feedback configuration to steering Talon FX " + motor.getDeviceID());

            // Keep calibration in module JSON, with one subtraction in YAMS. Remove any
            // magnet offset left by the fused-feedback path before sampling the absolute angle.
            var sensor = new MagnetSensorConfigs()
                .withMagnetOffset(0)
                .withAbsoluteSensorDiscontinuityPoint(1)
                .withSensorDirection(json.absoluteEncoderInverted
                    ? SensorDirectionValue.Clockwise_Positive
                    : SensorDirectionValue.CounterClockwise_Positive);
            requireOK(encoder.getConfigurator().apply(sensor), "configure CANcoder " + encoder.getDeviceID());
            var absolute = encoder.getAbsolutePosition();
            requireOK(absolute.setUpdateFrequency(50), "set CANcoder update frequency " + encoder.getDeviceID());
            requireOK(absolute.waitForUpdate(1.0).getStatus(),
                "read fresh CANcoder " + encoder.getDeviceID() + " before seeding steering");

            // The Supplier overload deliberately avoids attaching the encoder as Talon
            // external feedback, which would make YAMS request FusedCANcoder again.
            modules[i].getConfig().withAbsoluteEncoder(() -> absolute.refresh(false).getValue());
            var angle = modules[i].getConfig().getAbsoluteEncoderAngle();
            requireOK(motor.setPosition(angle), "seed steering Talon FX " + motor.getDeviceID());
        }
        return new SwerveDrive(config);
    }

    private static void requireOK(StatusCode status, String operation) {
        if (!status.isOK()) {
            throw new IllegalStateException("Cannot " + operation + ": " + status);
        }
    }
}
