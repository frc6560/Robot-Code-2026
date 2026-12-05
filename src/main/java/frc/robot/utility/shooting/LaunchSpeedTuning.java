package frc.robot.utility.shooting;

import frc.robot.utility.Dashboard;

/** Fixed launch-speed scale. Dashboard and legacy saved preferences never select this value. */
public final class LaunchSpeedTuning {
    public static final double DEFAULT_COEFFICIENT = 1.025;
    /** Legacy dashboard key, now published for display only. */
    public static final String REQUEST_KEY = "Shooter/Launch Speed Coefficient";
    /** Legacy preference key, retained for compatibility; never read or written. */
    public static final String PREFERENCE_KEY = "ShooterLaunchSpeedCoefficientV2";
    private static double nextTelemetry;
    private LaunchSpeedTuning() {}

    public static void initialize() {
        publish();
        Dashboard.getEntry(REQUEST_KEY).clearPersistent();
    }

    /** The same fixed scale applies before shooting, while disabled, and during every shot. */
    public static double update() {
        double now = org.wpilib.system.Timer.getTimestamp();
        if (now >= nextTelemetry) {
            nextTelemetry = now + 0.5;
            publish();
        }
        return DEFAULT_COEFFICIENT;
    }

    private static void publish() {
        Dashboard.putNumber(REQUEST_KEY, DEFAULT_COEFFICIENT);
        Dashboard.putString("Shooter/Launch Speed Coefficient Status",
            "Fixed in code: 1.025; dashboard edits ignored");
        Dashboard.putNumber("Fuel/Tuning/AppliedCoefficient", DEFAULT_COEFFICIENT);
    }
}
