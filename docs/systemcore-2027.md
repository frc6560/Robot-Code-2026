# Systemcore 2027 migration and hardware diagnosis

This is the full Robot-Code-2026 project, on branch `systemcore-full-2027`. The existing shooter,
indexer, rack intake, vision processing, shot model, B-Line autonomous routines, and fuel physics
remain in the project. The original working checkout and its simulation edits were preserved.

## What is verified

- All main and test Java sources compile with JDK 25 against WPILib 2027.0.0-alpha-8,
  Phoenix 26.70.0-alpha-2, and the actual YAGSL/YAMS v2026.11.24 sources.
- The actual new YAGSL JSON parser loads all four converted module configurations and their
  original CAN IDs, offsets, gearing, and Pigeon configuration.
- A targeted run of 76 tests covering mechanisms, shooting commands, shot calculations,
  autonomous path loading, fuel simulation, and Limelight parsing/lifetimes passed 74 tests.
- The two failures are the intake tests `rackSelectionsHoldAndRollersIgnoreEncoderExtension`
  and `sustainedTwoSecondSpikeLatchesRackOffDespiteEncoderAndKeepsRollersRunning`: they expect
  2,500 roller RPM while the current code requests 4,500. An independent run of the unchanged
  original 2026 intake sources/tests reproduced exactly those two failures (19/21 passed).
- Shell syntax and Git whitespace checks pass.

Source compilation used the real vendor implementations, without substitute API stubs. The
installed 2027 libraries and locally cached Jackson/json-simple dependencies were used. Vendor
sources were used for checking because the new vendor binaries were not available in the local cache.

A Gradle build/deploy and live hardware validation have **not** completed in this assistant session.
The session blocks Gradle's socket-based lock service and SSH connections to the Pi. No robot
services were restarted, no motor configuration was applied, and no movement was commanded.
The drivetrain integration tests still require the matching Phoenix 2027 desktop simulation binaries.
The full test suite is not certified passing; it also contains older hardware expectations that
conflict with current constants, described below.

## Get a robot report without deploying

Run this in a normal Mac terminal:

```sh
cd /Users/andrei/Robot-Code-2026/tmp/systemcore-full-2027
./tools/systemcore-diagnose.sh 10.65.60.200
```

The address is the Pi address observed during this session; the Mac was using 10.65.60.201.
Use the Pi's new address if DHCP changes it. SSH uses the `systemcore` account and your normal
SSH authentication. The script reads OS/network state, CAN links, USB driver binding, running
processes, runtime logs, and deployment metadata. It does not start/stop services, configure CAN
bit timing, or send motor outputs. It saves its output under `build/systemcore-diagnosis-*.log`.

## Deploy the read-only inventory

Use WPILib 2027 alpha8 / JDK 25 and a normal terminal with internet access to resolve the new
vendor dependencies:

```sh
cd /Users/andrei/Robot-Code-2026/tmp/systemcore-full-2027
export JAVA_HOME="$HOME/.wpilib/2027_alpha7/jdk"
./gradlew assemble
./gradlew deploy -ProbotHost=10.65.60.200
```

`assemble` compiles/packages the application without treating the existing hardware-test
expectations as evidence about the physical robot. `test` remains available separately.

Real deployments default to `-PdiagnosticsOnly=true -PscanAll=true`. The regular WPILib
`TimedRobot` loop runs, so the Driver Station receives the normal program-start/periodic status.
This does not simulate a code-present flag. The status still depends on a healthy Driver Station
connection and a successfully running program.

Look for the banner:

```
ROBOT-CODE-2026 / SYSTEMCORE 2027: READ-ONLY PREFLIGHT
```

And the NetworkTables entries:

- `/SmartDashboard/Systemcore/Program`
- `/SmartDashboard/Systemcore/DiagnosticsOnly`
- `/SmartDashboard/Systemcore/Heartbeat` (increases continuously)
- `/SmartDashboard/Systemcore/DriverStationAttached`
- `/SmartDashboard/CAN Inventory/Responding`
- `/SmartDashboard/CAN Inventory/NoResponse`
- `/SmartDashboard/CAN Inventory/<bus>/<device name> ID <id>/Status`

The Driver Station text display also shows the program mode, heartbeat, and CAN summary.
The scanner polls TalonFX IDs 0–62 on `Canivore`, preserving the named roles for configured
mechanisms and showing responding unexpected IDs as `Extra TalonFX <id>`. It does not identify
an unexpected controller's physical mechanism automatically.

Status meanings:

| Status | Meaning |
| --- | --- |
| `WAITING` | Waiting for a usable response; startup or a brief failed poll |
| `ONLINE` | Firmware and supply-voltage signals are valid, with supply data no older than two seconds |
| `NO_RESPONSE` | Three consecutive polls failed on an available bus; check ID, power, wiring, firmware, and bus choice |
| `BUS_UNAVAILABLE` | The bus itself failed; do not attribute that failure to an individual motor |
| `BUS_NOT_MAPPED` | The old roboRIO drivetrain bus has no explicit Pi bus mapping and was not polled |

Zero measured voltage alone does not mark a controller offline. The report separately publishes
Phoenix status, firmware, measured supply voltage, and time since the last valid response.
The inventory only creates device handles and reads status signals. It never calls motor control
requests, applies configurations, homes a mechanism, or changes neutral mode.

## Configured mechanism motors

These are code expectations, **not live observations**:

| Mechanism | CAN bus | TalonFX ID |
| --- | --- | ---: |
| Shooter right | Canivore | 15 |
| Shooter left | Canivore | 24 |
| Indexer floor | Canivore | 25 |
| Indexer second floor | Canivore | 0 |
| Indexer tunnel | Canivore | 16 |
| Intake deploy | Canivore | 20 |
| Intake left roller | Canivore | 36 |
| Intake right roller | Canivore | 18 |

**Existing configuration disagreement:** `Constants.IntakeConstants.DEPLOY_MOTOR_ID` is 20,
while `HardwareConfigurationTest` expects 26. That same test also expects an older 2,500 RPM
roller setting. The scanner checks both IDs and all other TalonFX IDs. Do not change a controller's
ID or bind ID 26 to the rack until its physical identity is confirmed.

## Drivetrain bus and full controls

The original drivetrain is configured on `rio`, a separate bus from `Canivore`:

| Module | Drive TalonFX | Steering TalonFX | CANcoder | Offset (degrees) |
| --- | ---: | ---: | ---: | ---: |
| Front left | 4 | 6 | 5 | 3.604 |
| Front right | 1 | 3 | 2 | 256.025 |
| Back left | 7 | 9 | 8 | 135.879 |
| Back right | 10 | 12 | 12 | 164.531 |

Pigeon2 ID 14 is on that same old `rio` bus. A TalonFX and CANcoder sharing numeric ID 12 is
valid because they use different device types.

A bare Pi and a USB CANivore do not expose the roboRIO's physical CAN port. Seeing eight
mechanism controllers through the CANivore does not establish the status of the eight drivetrain
motors, four CANcoders, or Pigeon. Inventory leaves that bus unmapped by default.

Once the actual drivetrain bus is known, inventory supports an explicit mapping:

```sh
./gradlew deploy -ProbotHost=10.65.60.200 -PdriveCanBus=ACTUAL_BUS_NAME
```

Replace `ACTUAL_BUS_NAME` with the confirmed bus name. This polls the expected drivetrain devices
on that bus as well. Do not use `Canivore` just because that is the only currently visible bus.

Full controls are selected with `-PdiagnosticsOnly=false` and the same explicit bus mapping.
They retain the original command bindings and autonomous routines, but are **not ready for
physical driving** until the 2027 swerve gains are retuned. Startup rejects missing bus mapping
and a zero steering proportional gain before constructing drivetrain hardware.

The old PID/feedforward units changed in the YAGSL/YAMS rewrite. The real-hardware
`modules/pidfproperties.json` gains were reset rather than guessing a conversion. Original gains
are retained in `legacy/2026/swerve-pidfproperties.json` for reference. Maximum angular velocity is
currently bounded to 2π rad/s in the new configuration and requires robot-specific validation.
YAMS handles cosine compensation, odometry, and telemetry through its new API; old YAGSL-only
heading/velocity compensation and unused characterization helper methods were removed.

## Platform changes and limitations

- WPILib packages/lifecycle, Java 25, Gradle 9.4.1, SystemCore deployment, and Phoenix CANBus
  construction are updated. Initialization is in the robot constructor, as required by the new framework.
- Only the used 2027 vendors remain. B-Line v0.9.1 is included as ported source because its 2026
  binary uses incompatible WPILib types. Its BSD license is packaged in `META-INF/LICENSE-BLine.txt`.
- The legacy scalar dashboard paths remain under `/SmartDashboard`. The autonomous chooser and
  dashboard command use 2027 tunables under `/Tunables`; mechanism objects use `/Telemetry`.
- The Pi has no SystemCore SmartIO PWM hardware. The logical LED state machine remains, but
  the physical strip output is unavailable and explicitly reported in `LED/HardwareStatus`.
- The new YAGSL release does not include the old MapleSim collision arena. That source is kept
  in `legacy/2026/RebuiltArena.java`. The separate fuel physics and shooting simulation remain;
  drivetrain field collisions require a replacement integration.
- Simulation angular position/velocity and DCMotor fields were converted with their correct units.
  Tests explicitly simulate the new framework's program-start notification before checking robot modes.
- Default preflight does not construct the full mechanism I/O, so no saved controller configuration
  or follower arrangement is overwritten during hardware discovery.
