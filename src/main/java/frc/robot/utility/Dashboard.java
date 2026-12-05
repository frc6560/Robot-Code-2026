package frc.robot.utility;

import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Tunables;

/** Keeps existing numeric dashboard paths, with 2027 tunables for commands and the auto chooser. */
public final class Dashboard {
  private static final Map<String, NetworkTableEntry> entries = new LinkedHashMap<>();
  private static final Map<String, TelemetryLoggable> objects = new LinkedHashMap<>();
  private Dashboard() {}

  public static NetworkTableEntry getEntry(String name) {
    return entries.computeIfAbsent(name,
        key -> NetworkTableInstance.getDefault().getEntry("/SmartDashboard/" + key));
  }
  public static void putNumber(String key, double value) { getEntry(key).setDouble(value); }
  public static double getNumber(String key, double fallback) { return getEntry(key).getDouble(fallback); }
  public static void putBoolean(String key, boolean value) { getEntry(key).setBoolean(value); }
  public static boolean getBoolean(String key, boolean fallback) { return getEntry(key).getBoolean(fallback); }
  public static void putString(String key, String value) { getEntry(key).setString(value); }
  public static String getString(String key, String fallback) { return getEntry(key).getString(fallback); }
  public static void putNumberArray(String key, double[] value) { getEntry(key).setDoubleArray(value); }
  public static void putData(String key, Object value) {
    if (value instanceof ComplexTunable tunable) Tunables.publish(key, tunable);
    if (value instanceof TelemetryLoggable loggable) objects.put(key, loggable);
  }
  public static void update() {
    objects.forEach((key, value) -> Telemetry.log("SmartDashboard/" + key, value));
  }
}
