package frc.robot.subsystems.shooter;

import frc.robot.utility.Dashboard;
import java.util.function.BooleanSupplier;


import org.wpilib.math.util.MathUtil;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputMode;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputs;

/**
 * Flywheel control modelled on 6328's 2026 robot. The goal is never sent to the Talon directly:
 * a rate limiter walks a setpoint toward it no faster than the power budget can accelerate the
 * wheel, and the Talon tracks that setpoint with a Java-side kS/kV/kA feedforward plus its own kP.
 */
public class Shooter extends SubsystemBase implements AutoCloseable {
    private static final double LOOP_PERIOD_SECS = 0.02;

    private final ShooterIO io;
    private final BooleanSupplier idleAllowed;
    private final ShooterIO.ShooterIOInputs inputs = new ShooterIO.ShooterIOInputs();
    private final ShooterIOOutputs outputs = new ShooterIOOutputs();

    private final Debouncer leaderConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);
    private final Debouncer followerConnectedDebouncer = new Debouncer(0.5, DebounceType.FALLING);
    private static final java.util.concurrent.atomic.AtomicInteger nextAlertId = new java.util.concurrent.atomic.AtomicInteger();
    private final String alertId = "shooter-" + nextAlertId.getAndIncrement();
    private final Alert leaderDisconnected = new Alert(alertId + "-leader-disconnected", "Flywheel leader motor disconnected!", Level.HIGH);
    private final Alert followerDisconnected = new Alert(alertId + "-follower-disconnected", "Flywheel follower motor disconnected!", Level.HIGH);

    // Requested behavior, set by commands.
    private double goalRadsPerSec = 0.0;
    private boolean bangBang = false;
    private boolean idle = false;
    private double characterizationVolts = Double.NaN;
    private boolean pitCoastMode = false;

    // Rate limiter state.
    private double setpointRadsPerSec = 0.0;
    private double filteredAccel = 0.0;
    private boolean nonZeroAccel = false;
    private boolean atGoal = false;
    private double nextTelemetry;

    private boolean withinTolerancekS = false;
    private boolean withinTolerancekV = false;

    public Shooter(ShooterIO io) {
        this(io, () -> true);
    }

    public Shooter(ShooterIO io, BooleanSupplier idleAllowed) {
        this.io = io;
        this.idleAllowed = idleAllowed;
    }

    /**
     * Track the given flywheel speed with the Talon velocity loop.
     * @param rpm Desired flywheel RPM
     */
    public void setGoal(double rpm) {
        setGoal(rpm, false);
    }

    /**
     * @param rpm Desired flywheel RPM
     * @param bangBang Open-loop feedforward, multiplied by {@link ShooterConstants#BANGBANG_CONSTANT}
     *     while below the setpoint. Recovers faster between long shots at the cost of some ripple.
     */
    public void setGoal(double rpm, boolean bangBang) {
        goalRadsPerSec = Units.rotationsPerMinuteToRadiansPerSecond(rpm);
        this.bangBang = bangBang;
        idle = false;
    }

    /** Hold the enabled idle speed with the same velocity loop used for shooting. */
    public void setIdle() {
        if (!RobotState.isEnabled() || pitCoastMode || !idleAllowed.getAsBoolean()) {
            stop();
            return;
        }
        goalRadsPerSec = Units.rotationsPerMinuteToRadiansPerSecond(ShooterConstants.FLYWHEEL_IDLE_RPM);
        bangBang = false;
        idle = true;
    }

    public void stop() {
        goalRadsPerSec = 0.0;
        bangBang = false;
        idle = false;
    }

    /** Zero output so the wheel can be turned by hand. Flywheels already use coast as their neutral mode. */
    public void setPitCoastMode(boolean enabled) {
        pitCoastMode = enabled;
        stop();
    }

    public boolean isHardwareReady() {
        return inputs.leaderConnected && inputs.followerConnected && !pitCoastMode;
    }

    public double getGoalRPM() {
        return Units.radiansPerSecondToRotationsPerMinute(goalRadsPerSec);
    }

    public double getSetpointRPM() {
        return Units.radiansPerSecondToRotationsPerMinute(setpointRadsPerSec);
    }

    public double getCurrentRPM() {
        return Units.radiansPerSecondToRotationsPerMinute(inputs.velocityRadsPerSec);
    }

    /**
     * True once the rate-limited setpoint has reached a non-idle goal. This deliberately ignores the
     * encoder, so a ball strike mid-volley doesn't drop it; gate the actual release on measured speed
     * using the trajectory model or {@link #withinTolerance}.
     */
    public boolean atTarget() {
        return atGoal && !idle && getGoalRPM() >= 60.0;
    }

    /** Measured speed is within the given band of the goal. */
    public boolean withinTolerance(double toleranceRPM) {
        return Math.abs(getCurrentRPM() - getGoalRPM()) < toleranceRPM;
    }

    public boolean isWithinTolerancekS() {
        return withinTolerancekS;
    }

    public boolean isWithinTolerancekV() {
        return withinTolerancekV;
    }

    @Override
    public void periodic() {
        if (idle && !idleAllowed.getAsBoolean()) stop();
        io.updateInputs(inputs);

        leaderDisconnected.set(!leaderConnectedDebouncer.calculate(inputs.leaderConnected));
        followerDisconnected.set(!followerConnectedDebouncer.calculate(inputs.followerConnected));

        outputs.kP = ShooterConstants.kP;
        outputs.kD = ShooterConstants.kD;

        if (RobotState.isDisabled() || pitCoastMode || (goalRadsPerSec <= 0.0 && Double.isNaN(characterizationVolts))) {
            stopOutputs();
        } else if (!Double.isNaN(characterizationVolts)) {
            outputs.mode = ShooterIOOutputMode.VOLTAGE;
            outputs.voltage = characterizationVolts;
            setpointRadsPerSec = inputs.velocityRadsPerSec;
            atGoal = false;
        } else {
            runVelocity(goalRadsPerSec, bangBang, idle);
        }

        io.applyOutputs(outputs);

        double now = Timer.getTimestamp();
        if (org.wpilib.framework.RobotBase.isReal() && now < nextTelemetry) return;
        nextTelemetry = now + 0.5;
        Dashboard.putNumber("Power/TalonSupplyVolts", inputs.supplyVoltage);
        Dashboard.putNumber("Shooter/SupplyVoltage", inputs.supplyVoltage);
        Dashboard.putNumber("Shooter/GoalRPM", getGoalRPM());
        Dashboard.putNumber("Shooter/CurrentRPM", getCurrentRPM());
        Dashboard.putBoolean("Shooter/AtTarget", atTarget());
        Dashboard.putBoolean("Shooter/LeaderConnected", inputs.leaderConnected);
        Dashboard.putBoolean("Shooter/FollowerConnected", inputs.followerConnected);
        Dashboard.putNumber("Shooter/VelocityRadsPerSec", inputs.velocityRadsPerSec);
        Dashboard.putNumber("Shooter/LeaderPositionRotations", inputs.leaderPositionRotations);
        Dashboard.putNumber("Shooter/LeaderVelocityRPS", inputs.leaderVelocityRPS);
        Dashboard.putNumber("Shooter/LeaderAppliedVolts", inputs.leaderAppliedVolts);
        Dashboard.putNumber("Shooter/LeaderCurrentAmps", inputs.leaderCurrentAmps);
        Dashboard.putNumber("Shooter/LeaderTempCelsius", inputs.leaderTempCelsius);
        Dashboard.putNumber("Shooter/FollowerPositionRotations", inputs.followerPositionRotations);
        Dashboard.putNumber("Shooter/FollowerVelocityRPS", inputs.followerVelocityRPS);
        Dashboard.putNumber("Shooter/FollowerAppliedVolts", inputs.followerAppliedVolts);
        Dashboard.putNumber("Shooter/FollowerCurrentAmps", inputs.followerCurrentAmps);
        Dashboard.putNumber("Shooter/FollowerTempCelsius", inputs.followerTempCelsius);
        Dashboard.putNumber("Shooter/LeaderRPM", inputs.leaderVelocityRPS * 60.0);
        Dashboard.putNumber("Shooter/FollowerRPM", inputs.followerVelocityRPS * 60.0);
        double motorTargetRPM = outputs.mode == ShooterIOOutputMode.COAST ? 0.0
            : !Double.isNaN(characterizationVolts) ? Double.NaN
            : Units.radiansPerSecondToRotationsPerMinute(outputs.velocityRadsPerSec) / ShooterConstants.FLYWHEEL_GEAR_RATIO;
        Dashboard.putNumber("Shooter/LeaderTargetRPM", motorTargetRPM);
        Dashboard.putNumber("Shooter/FollowerTargetRPM", org.wpilib.framework.RobotBase.isReal() ? -motorTargetRPM : motorTargetRPM);

    }

    private void runVelocity(double goal, boolean bangBang, boolean idle) {
        // Acceleration ceiling from the power budget. Electrical power in is I*(I*R + backEmf),
        // so a fixed watt budget is a quadratic in stator current; the bus voltage caps it again
        // once back-EMF eats most of the bus. The Talon's stator limit is the last ceiling.
        // Hub shots run at up to ~85% of free speed through the 12:18 reduction, so planning against
        // a pessimistic bus (6328 used 10 V in sim) would stall the ramp short of the goal.
        // The Pi has no controller-board VIN sensor. Real IO supplies the Talon CAN measurement.
        double vBus = Double.isFinite(inputs.supplyVoltage) ? Math.max(0.0, inputs.supplyVoltage) : 0.0;
        double supplyBudget = RobotState.isAutonomous()
            ? ShooterConstants.FLYWHEEL_SUPPLY_BUDGET_AUTO
            : ShooterConstants.FLYWHEEL_SUPPLY_BUDGET_TELEOP;
        double powerBudget = supplyBudget * vBus * ShooterConstants.FLYWHEEL_EFFICIENCY;
        var gearbox = ShooterConstants.FLYWHEEL_GEARBOX;
        double backEmf = setpointRadsPerSec / gearbox.Kv;

        double maxStatorCurrent =
            (-backEmf + Math.sqrt(backEmf * backEmf + 4.0 * gearbox.R * powerBudget))
                / (2.0 * gearbox.R);
        double voltageLimitedCurrent = Math.max(0.0, (vBus - backEmf) / gearbox.R);
        maxStatorCurrent = Math.min(maxStatorCurrent, voltageLimitedCurrent);
        maxStatorCurrent = Math.min(maxStatorCurrent,
            ShooterConstants.FLYWHEEL_STATOR_CURRENT_LIMIT * ShooterConstants.FLYWHEEL_MOTOR_COUNT);

        // Friction eats the torque that kS volts buys.
        double maxAccelFromCurrent =
            (gearbox.getTorque(maxStatorCurrent) - gearbox.getTorque(ShooterConstants.FF_kS / gearbox.R))
                / ShooterConstants.FLYWHEEL_MOI;
        maxAccelFromCurrent = Math.clamp(maxAccelFromCurrent, 0.0, ShooterConstants.FLYWHEEL_MAX_ACCELERATION);

        // Slowing down must not depend on available positive acceleration. At low battery
        // voltage the spin-up ceiling can be zero above the achievable free speed; using
        // it for deceleration would latch the old high setpoint after returning to idle.
        double error = goal - setpointRadsPerSec;
        double rampAcceleration = maxAccelFromCurrent;
        if (error < 0.0) {
            double brakingCurrent = ShooterConstants.FLYWHEEL_STATOR_CURRENT_LIMIT
                * ShooterConstants.FLYWHEEL_MOTOR_COUNT;
            rampAcceleration = Math.min(ShooterConstants.FLYWHEEL_MAX_ACCELERATION,
                gearbox.getTorque(brakingCurrent) / ShooterConstants.FLYWHEEL_MOI);
        }
        // Walk the setpoint toward the goal; hardware still enforces current limits.
        double maxStep = rampAcceleration * LOOP_PERIOD_SECS;
        double rawAccel;
        if (Math.abs(error) <= maxStep) {
            setpointRadsPerSec = goal;
            rawAccel = error / LOOP_PERIOD_SECS;
        } else {
            setpointRadsPerSec += Math.copySign(maxStep, error);
            rawAccel = Math.copySign(rampAcceleration, error);
        }
        // The limiter's implied acceleration is a square wave; low-pass it before it hits kA.
        if (!nonZeroAccel) {
            filteredAccel = rawAccel;
        } else {
            filteredAccel += (rawAccel - filteredAccel) * LOOP_PERIOD_SECS
                / ShooterConstants.FLYWHEEL_ACCEL_FILTER_TIME_CONSTANT;
        }
        nonZeroAccel = true;

        atGoal = Math.abs(setpointRadsPerSec - goal) <= ShooterConstants.AT_GOAL_EPSILON;

        outputs.mode = bangBang ? ShooterIOOutputMode.VOLTAGE : ShooterIOOutputMode.VELOCITY;
        outputs.velocityRadsPerSec = setpointRadsPerSec;
        outputs.feedforwardVolts = Math.signum(setpointRadsPerSec) * ShooterConstants.FF_kS
            + setpointRadsPerSec * ShooterConstants.FF_kV
            + filteredAccel * ShooterConstants.FF_kA;
        outputs.voltage = outputs.feedforwardVolts;
        if (bangBang) {
            if (inputs.velocityRadsPerSec < setpointRadsPerSec) {
                outputs.voltage *= ShooterConstants.BANGBANG_CONSTANT;
            }
        } else if (!idle) {
            outputs.velocityRadsPerSec += ShooterConstants.PID_SETPOINT_OFFSET;
        }
    }

    /** Coast, and re-seed the rate limiter from the measured speed so the next spin-up starts there. */
    private void stopOutputs() {
        outputs.mode = ShooterIOOutputMode.COAST;
        outputs.velocityRadsPerSec = 0.0;
        outputs.feedforwardVolts = 0.0;
        outputs.voltage = 0.0;
        atGoal = false;
        setpointRadsPerSec = inputs.velocityRadsPerSec;
    }

    /**
     * Ramps voltage slowly and fits kS (intercept) and kV (slope) by least squares when cancelled,
     * then checks the fit against the configured feedforward.
     */
    public Command feedforwardCharacterizationCommand() {
        // Fixed-size least-squares accumulator: n, sumX, sumY, sumXY, sumX2.
        double[] samples = new double[5];
        Timer timer = new Timer();

        return Commands.sequence(
                runOnce(() -> {
                    java.util.Arrays.fill(samples, 0);
                    characterizationVolts = 0.0;
                }),
                run(() -> characterizationVolts = 0.0)
                    .withTimeout(ShooterConstants.FF_CHARACTERIZATION_START_DELAY),
                runOnce(timer::restart),
                run(() -> {
                    characterizationVolts =
                        Math.min(timer.get() * ShooterConstants.FF_CHARACTERIZATION_RAMP_RATE, 12.0);
                    double x = inputs.velocityRadsPerSec;
                    samples[0]++;
                    samples[1] += x;
                    samples[2] += characterizationVolts;
                    samples[3] += x * characterizationVolts;
                    samples[4] += x * x;
                }))
            .finallyDo(() -> {
                characterizationVolts = Double.NaN;
                stop();
                reportCharacterization(samples);
            })
            .withName("Shooter FF Characterization");
    }

    private void reportCharacterization(double[] samples) {
        double n = samples[0];
        if (n < 2) {
            Dashboard.putString("Shooter/FF/Status", "Not enough samples");
            return;
        }
        double sumX = samples[1], sumY = samples[2], sumXY = samples[3], sumX2 = samples[4];
        double denominator = n * sumX2 - sumX * sumX;
        if (denominator == 0.0) {
            Dashboard.putString("Shooter/FF/Status", "Flywheel never moved");
            return;
        }
        double kV = (n * sumXY - sumX * sumY) / denominator;
        double kS = (sumY - kV * sumX) / n;

        withinTolerancekS = Math.abs(kS - ShooterConstants.FF_kS) <= ShooterConstants.FF_kS_TOLERANCE;
        withinTolerancekV = Math.abs(kV - ShooterConstants.FF_kV) <= ShooterConstants.FF_kV_TOLERANCE;

        Dashboard.putString("Shooter/FF/Status", "Complete");
        Dashboard.putNumber("Shooter/FF/kS", kS);
        Dashboard.putNumber("Shooter/FF/kV", kV);
        Dashboard.putBoolean("Shooter/FF/WithinTolerancekS", withinTolerancekS);
        Dashboard.putBoolean("Shooter/FF/WithinTolerancekV", withinTolerancekV);
    }
    @Override
    public void close() {
        leaderDisconnected.close();
        followerDisconnected.close();
        org.wpilib.command2.CommandScheduler.getInstance().unregisterSubsystem(this);
    }
}
