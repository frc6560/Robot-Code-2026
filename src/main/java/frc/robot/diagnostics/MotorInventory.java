package frc.robot.diagnostics;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;
import frc.robot.utility.Dashboard;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.driverstation.DriverStationDisplay;
import org.wpilib.system.Timer;

/** Read-only firmware/voltage polling. Never configures a controller or sends a control request. */
public final class MotorInventory implements AutoCloseable {
  private static final class Probe {
    final String name;
    final int id;
    final String bus;
    final AutoCloseable device;
    final StatusSignal<Integer> firmware;
    final StatusSignal<?> voltage;
    int failures;
    double lastSeen = Double.NaN;
    String state = "WAITING";
    Probe(String name, int id, String bus, AutoCloseable device,
        StatusSignal<Integer> firmware, StatusSignal<?> voltage) {
      this.name = name; this.id = id; this.bus = bus; this.device = device;
      this.firmware = firmware; this.voltage = voltage;
    }
  }
  private final List<Probe> probes = new ArrayList<>();
  private final Map<String, CANBus> buses = new LinkedHashMap<>();
  private final String driveBus = System.getProperty("robot.driveCanBus", Constants.DrivebaseConstants.CAN_BUS);
  private int cursor;
  private double nextProbe;
  private double nextReport;

  public MotorInventory() {
    talon("Shooter right", Constants.ShooterConstants.RIGHT_FLYWHEEL_ID, Constants.ShooterConstants.CAN_BUS);
    talon("Shooter left", Constants.ShooterConstants.LEFT_FLYWHEEL_ID, Constants.ShooterConstants.CAN_BUS);
    talon("Indexer floor", Constants.IndexerConstants.FLOOR_MOTOR_ID, Constants.IndexerConstants.CAN_BUS);
    talon("Indexer second floor", Constants.IndexerConstants.FLOOR_SECONDARY_MOTOR_ID, Constants.IndexerConstants.CAN_BUS);
    talon("Indexer tunnel", Constants.IndexerConstants.TUNNEL_MOTOR_ID, Constants.IndexerConstants.CAN_BUS);
    talon("Intake deploy", Constants.IntakeConstants.DEPLOY_MOTOR_ID, Constants.IntakeConstants.CAN_BUS);
    talon("Intake left roller", Constants.IntakeConstants.LEFT_ROLLER_MOTOR_ID, Constants.IntakeConstants.CAN_BUS);
    talon("Intake right roller", Constants.IntakeConstants.RIGHT_ROLLER_MOTOR_ID, Constants.IntakeConstants.CAN_BUS);
    if (driveBus.isBlank()) {
      Dashboard.putString("Systemcore/Swerve", "BUS_NOT_MAPPED: drivetrain bus explicitly empty; 8 motors, 4 CANcoders, Pigeon 14 not polled");
    } else {
      String[] names = {"Front left", "Front right", "Back left", "Back right"};
      int[] drives = {4, 1, 7, 10}, steering = {6, 3, 9, 12}, encoders = {5, 2, 8, 12};
      for (int i = 0; i < names.length; i++) {
        talon(names[i] + " drive", drives[i], driveBus);
        talon(names[i] + " steering", steering[i], driveBus);
        var encoder = new CANcoder(encoders[i], bus(driveBus));
        probes.add(new Probe(names[i] + " encoder", encoders[i], driveBus, encoder,
            encoder.getVersion(false), encoder.getSupplyVoltage(false)));
      }
      var pigeon = new Pigeon2(14, bus(driveBus));
      probes.add(new Probe("Pigeon", 14, driveBus, pigeon,
          pigeon.getVersion(false), pigeon.getSupplyVoltage(false)));
      Dashboard.putString("Systemcore/Swerve", "Read-only polling on " + driveBus);
    }
    if (Boolean.parseBoolean(System.getProperty("robot.scanAll", "false"))) {
      for (int id = 0; id <= 62; id++) {
        final int deviceId = id;
        if (probes.stream().noneMatch(p -> p.id == deviceId && p.device instanceof TalonFX
            && p.bus.equals(Constants.ShooterConstants.CAN_BUS))) {
          talon("Extra TalonFX " + id, id, Constants.ShooterConstants.CAN_BUS);
        }
      }
    }
    System.out.println("SYSTEMCORE FULL PROJECT: READ-ONLY CAN INVENTORY; no motor outputs or configurations");
    System.out.println("Expected mechanism TalonFX IDs: 0, 15, 16, 18, 20, 24, 25, 36 on Canivore");
    System.out.println(driveBus.isBlank()
        ? "Swerve: no bus selected; drivetrain not polled."
        : "Swerve CAN bus: " + driveBus);
  }

  private CANBus bus(String name) { return buses.computeIfAbsent(name, CANBus::new); }
  private void talon(String name, int id, String busName) {
    var motor = new TalonFX(id, bus(busName));
    probes.add(new Probe(name, id, busName, motor,
        motor.getVersion(false), motor.getSupplyVoltage(false)));
  }

  public void periodic() {
    double now = Timer.getTimestamp();
    if (!probes.isEmpty() && now >= nextProbe) {
      nextProbe = now + 0.02;
      Probe p = probes.get(cursor++ % probes.size());
      var busStatus = bus(p.bus).getStatus();
      BaseStatusSignal.refreshAll(p.firmware, p.voltage);
      String state;
      if (!busStatus.Status.isOK()) state = "BUS_UNAVAILABLE";
      else if (p.firmware.getStatus().isOK() && p.voltage.getStatus().isOK()
          && p.voltage.getTimestamp().isValid() && p.voltage.getTimestamp().getLatency() <= 2.0) {
        p.failures = 0;
        p.lastSeen = now;
        state = "ONLINE";
      } else {
        p.failures++;
        state = p.failures >= 3 ? "NO_RESPONSE" : "WAITING";
      }
      String key = "CAN Inventory/" + p.bus + "/" + p.name + " ID " + p.id;
      Dashboard.putString(key + "/Status", state);
      Dashboard.putString(key + "/PhoenixStatus", p.firmware.getStatus().toString());
      Dashboard.putNumber(key + "/Firmware", p.firmware.getValueAsDouble());
      Dashboard.putNumber(key + "/SupplyVolts", p.voltage.getStatus().isOK()
          ? p.voltage.getValueAsDouble() : Double.NaN);
      Dashboard.putNumber(key + "/SecondsSinceResponse", Double.isNaN(p.lastSeen)
          ? -1 : now - p.lastSeen);
      if (!state.equals(p.state)) {
        if (!p.name.startsWith("Extra ") || state.equals("ONLINE")) System.out.printf("CAN %s | %s ID %d | %s | %s | supply=%.2f V%n",
            p.bus, p.name, p.id, state, p.firmware.getStatus(),
            p.voltage.getStatus().isOK() ? p.voltage.getValueAsDouble() : Double.NaN);
        p.state = state;
      }
    }
    if (now >= nextReport) {
      nextReport = now + 2;
      for (var e : buses.entrySet()) {
        var s = e.getValue().getStatus();
        String key = "CAN Inventory/" + e.getKey();
        Dashboard.putString(key + "/BusStatus", s.Status.toString());
        Dashboard.putNumber(key + "/Utilization", s.BusUtilization);
        Dashboard.putNumber(key + "/BusOffCount", s.BusOffCount);
        Dashboard.putNumber(key + "/TxErrors", s.TEC);
        Dashboard.putNumber(key + "/RxErrors", s.REC);
      }
      long online = probes.stream().filter(p -> p.state.equals("ONLINE")).count();
      String missing = probes.stream().filter(p -> !p.name.startsWith("Extra ") && p.state.equals("NO_RESPONSE"))
          .map(p -> p.name + " (" + p.bus + ":" + p.id + ")").collect(java.util.stream.Collectors.joining(", "));
      Dashboard.putString("CAN Inventory/NoResponse", missing);
      Dashboard.putNumber("CAN Inventory/Responding", online);
      DriverStationDisplay.addData("CAN", online + " devices responding");
      DriverStationDisplay.addData("No response", missing.isEmpty() ? "None among polled expected devices" : missing);
      DriverStationDisplay.addData("Swerve bus", driveBus.isBlank() ? "UNMAPPED; not polled" : driveBus);
    }
  }

  @Override public void close() {
    for (var p : probes) {
      try { p.device.close(); } catch (Exception e) { System.err.println("Closing " + p.name + ": " + e); }
    }
  }
}
