# Systemcore 2027 migration

This checkout runs the full robot application. Startup constructs `RobotContainer` and installs
its normal driver and operator bindings, subsystem defaults, vision, and autonomous chooser.
Teleop uses the existing field-oriented drive controls and robot configuration limits.

## Platform changes

- WPILib 2027 alpha8, Java 25, Gradle 9.4.1, and Systemcore deployment replace the 2026 toolchain.
- WPILib packages, units, robot lifecycle callbacks, dashboard APIs, and simulation APIs use
  their 2027 equivalents. Initialization runs in the Robot constructor.
- YAGSL/YAMS builds the drivetrain from the existing JSON. Real steering uses Talon rotor
  feedback, seeded once from a fresh CANcoder absolute angle. The parser's external-feedback
  path is disabled because it unconditionally requests Pro-only FusedCANcoder.
  CANcoder hardware magnet offsets are zeroed; module JSON offsets are subtracted once in software.
  Startup stops with a specific hardware error if configuration or fresh-angle seeding fails.
  Module IDs, encoder offsets, gearing, and wheel dimensions remain in the deployed JSON.
- Drivetrain Talon FX controllers, CANcoders, and Pigeon 2 use the Canivore bus, matching
  the updated wiring. Mechanisms retain their configured IDs on Canivore.
- Drive PID and feedforward gains convert from the old adapter's meters-per-second units
  to the new controller's wheel rotations. Steering gains retain their mechanism-rotation units.
- Phoenix 26.70 requires compatible 26.70 device firmware.
- Shooter power budgeting reads supply voltage from its Talon instead of the controller HAL,
  since the Pi has no SmartIO VIN sensor. The value is published at
  /SmartDashboard/Shooter/SupplyVoltage. The Driver Station built-in battery display still
  depends on the controller power hardware. Simulation retains its simulated battery input.
- B-Line source is ported locally to the 2027 APIs, retaining its license.
- Existing scalar dashboard paths remain under /SmartDashboard. The autonomous chooser and
  dashboard commands use the 2027 /Tunables interface.
- The Raspberry Pi has no Systemcore SmartIO PWM output. The addressable LED hardware
  adapter therefore stays inactive on this target; the rest of the real mechanism IO is active.
- Fuel simulation remains available. The older MapleSim arena source is retained under
  legacy/2026 because the new swerve library does not expose its former arena integration.

## Deployment

Run from this checkout with the WPILib 2027 Java 25 JDK selected:

```sh
./gradlew deploy -PteamNumber=6560
```

An explicit robot address is supported when required:

```sh
./gradlew deploy -PteamNumber=6560 -ProbotHost=10.65.60.201
```

Build success alone does not deploy; use the deploy task. No mode-selection flags are required.
The full application starts on every deployment.

## Steering calibration

Keep the robot disabled with the wheels facing forward. After deploying the rotor-feedback
change, read /SmartDashboard/Swerve/<module>/AbsoluteEncoderDeg. This field now uses the
CANcoder AbsolutePosition signal with zero hardware magnet offset, in [0, 360) degrees.
Set the module JSON absoluteEncoderOffset to that reading and redeploy. AngleDeg is the
calibrated steering angle from rotor feedback; it should be near zero with aligned wheels.
Do not reuse cumulative angle screenshots from the failed fused-feedback configuration.
The e50025b offsets were reverted because their calculation assumed successful external-feedback
configuration, which the unlicensed Talons rejected. The original pre-calibration offsets are
restored pending a fresh absolute calibration.

## Validation

All main and test sources compile against the installed 2027 WPILib and cached vendor binaries.
The local regression run passes 79 of 81 tests, including gain conversion and configured
CAN-address checks, plus a scheduler regression for unavailable controller VIN. The two existing intake failures expect 2500 RPM while the original
configuration uses 4500 RPM; those failures also occur on the unchanged 2026 baseline. Physical drivetrain behavior
requires deployment and a Driver Station session; compilation does not verify wheel direction
or steering calibration.
