package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOTalonFX implements ShooterIO {
    private final TalonFX leaderMotor;
    private final TalonFX followerMotor;

    private final VelocityVoltage velocityControl = new VelocityVoltage(0).withSlot(0);
    private final VoltageOut voltageControl = new VoltageOut(0);
    private final NeutralOut coastControl = new NeutralOut();

    private final Slot0Configs slot0 = new Slot0Configs();
    private double prevkP = Double.NaN;
    private double prevkD = Double.NaN;

    private final StatusSignal<Angle> leaderPosition;
    private final StatusSignal<AngularVelocity> leaderVelocity;
    private final StatusSignal<Voltage> leaderVoltage;
    private final StatusSignal<Voltage> leaderSupplyVoltage;
    private final StatusSignal<Current> leaderCurrent;
    private final StatusSignal<Temperature> leaderTemp;

    private final StatusSignal<AngularVelocity> followerVelocity;
    private final StatusSignal<Voltage> followerVoltage;
    private final StatusSignal<Current> followerCurrent;
    private final StatusSignal<Temperature> followerTemp;

    private final BaseStatusSignal[] refreshGroup0;
    private final BaseStatusSignal[] refreshGroup1;
    public ShooterIOTalonFX() {
        leaderMotor = new TalonFX(ShooterConstants.RIGHT_FLYWHEEL_ID, new CANBus(ShooterConstants.CAN_BUS));
        followerMotor = new TalonFX(ShooterConstants.LEFT_FLYWHEEL_ID, new CANBus(ShooterConstants.CAN_BUS));

        configureLeaderMotor();
        configureFollowerMotor();

        leaderPosition = leaderMotor.getPosition();
        leaderVelocity = leaderMotor.getVelocity();
        leaderVoltage = leaderMotor.getMotorVoltage();
        leaderSupplyVoltage = leaderMotor.getSupplyVoltage();
        leaderCurrent = leaderMotor.getSupplyCurrent();
        leaderTemp = leaderMotor.getDeviceTemp();

        followerVelocity = followerMotor.getVelocity();
        followerVoltage = followerMotor.getMotorVoltage();
        followerCurrent = followerMotor.getSupplyCurrent();
        followerTemp = followerMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            leaderPosition, leaderVelocity, leaderVoltage, leaderSupplyVoltage, leaderCurrent, leaderTemp,
            followerVelocity, followerVoltage, followerCurrent, followerTemp
        );

        leaderMotor.optimizeBusUtilization();
        followerMotor.optimizeBusUtilization();
        followerMotor.getPosition().setUpdateFrequency(2.0);


        refreshGroup0 = new BaseStatusSignal[] {
            leaderPosition, leaderVelocity, leaderVoltage, leaderSupplyVoltage, leaderCurrent, leaderTemp
        };
        refreshGroup1 = new BaseStatusSignal[] {
            followerVelocity, followerVoltage, followerCurrent, followerTemp
        };
    }

    private void configureLeaderMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        // kS/kV/kA live in Java and arrive as an arbitrary feedforward; the Talon runs P/D only.
        config.Slot0.kP = ShooterConstants.kP;
        config.Slot0.kI = ShooterConstants.kI;
        config.Slot0.kD = ShooterConstants.kD;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = ShooterConstants.RIGHT_FLYWHEEL_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ShooterConstants.FLYWHEEL_STATOR_CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = ShooterConstants.FLYWHEEL_SUPPLY_CURRENT_LIMIT;

        config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.0;

        leaderMotor.getConfigurator().apply(config);
        slot0.withKP(ShooterConstants.kP).withKI(ShooterConstants.kI).withKD(ShooterConstants.kD);
        prevkP = ShooterConstants.kP;
        prevkD = ShooterConstants.kD;
    }

    private void configureFollowerMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ShooterConstants.FLYWHEEL_STATOR_CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = ShooterConstants.FLYWHEEL_SUPPLY_CURRENT_LIMIT;

        followerMotor.getConfigurator().apply(config);
        followerMotor.setControl(new Follower(leaderMotor.getDeviceID(), MotorAlignmentValue.Opposed));
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        inputs.leaderConnected = BaseStatusSignal.refreshAll(refreshGroup0).isOK();
        inputs.followerConnected = BaseStatusSignal.refreshAll(refreshGroup1).isOK();

        inputs.supplyVoltage = leaderSupplyVoltage.getStatus().isOK()
            ? leaderSupplyVoltage.getValueAsDouble() : 0.0;
        inputs.leaderPositionRotations = leaderPosition.getValueAsDouble();
        inputs.leaderVelocityRPS = leaderVelocity.getValueAsDouble();
        inputs.leaderAppliedVolts = leaderVoltage.getValueAsDouble();
        inputs.leaderCurrentAmps = leaderCurrent.getValueAsDouble();
        inputs.leaderTempCelsius = leaderTemp.getValueAsDouble();

        inputs.followerPositionRotations = followerMotor.getPosition().getValueAsDouble();
        inputs.followerVelocityRPS = followerVelocity.getValueAsDouble();
        inputs.followerAppliedVolts = followerVoltage.getValueAsDouble();
        inputs.followerCurrentAmps = followerCurrent.getValueAsDouble();
        inputs.followerTempCelsius = followerTemp.getValueAsDouble();

        inputs.velocityRadsPerSec =
            inputs.leaderVelocityRPS * ShooterConstants.FLYWHEEL_GEAR_RATIO * 2.0 * Math.PI;
    }

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
        if (outputs.kP != prevkP || outputs.kD != prevkD) {
            slot0.withKP(outputs.kP).withKD(outputs.kD);
            leaderMotor.getConfigurator().apply(slot0);
            prevkP = outputs.kP;
            prevkD = outputs.kD;
        }

        switch (outputs.mode) {
            case VELOCITY -> {
                double motorRPS =
                    outputs.velocityRadsPerSec / (2.0 * Math.PI) / ShooterConstants.FLYWHEEL_GEAR_RATIO;
                leaderMotor.setControl(
                    velocityControl.withVelocity(motorRPS).withFeedForward(outputs.feedforwardVolts));
            }
            case VOLTAGE -> leaderMotor.setControl(voltageControl.withOutput(outputs.voltage));
            case COAST -> leaderMotor.setControl(coastControl);
        }
    }
}
