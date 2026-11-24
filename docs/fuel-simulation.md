# Visible fuel simulation

Run `./gradlew simulateJava`. In the simulated Driver Station, select an alliance,
assign the Xbox controller to port 0, select Teleoperated, and enable.

In AdvantageScope, use **File > Import Layout...** and open
`docs/advantagescope-fuel-sim.json`. Connect to the simulator's NT4 server at
`127.0.0.1`. The layout selects the 2026 field, KitBot robot, and the field's yellow
Fuel model. The robot code creates actual ball poses; AdvantageScope renders them.

Existing controls remain the source of shooting requests:

- **RT:** aim at the hub, spin up, and feed when the existing readiness gates pass.
- **Y:** use the same calculated shot and feed gates while aiming manually.
- **B:** shoot at the existing fixed 2400 RPM, feeding once the wheel is within tolerance.

The hopper starts with unlimited preload. No intake collection is required. A shot
requires forward measured tunnel speed, a forward tunnel request, an enabled robot,
and a spinning flywheel. Releasing feed, reversing the tunnel, and disabling stop
new launches. Balls already in flight continue moving while disabled.

For an existing layout, add these sources to a **3D Field** tab:

| NetworkTables source | Display type | Selection |
| --- | --- | --- |
| `/SmartDashboard/Swerve/Pose` | Robot | 2026 KitBot |
| `/SmartDashboard/Sim/Fuel/Balls` | Game Piece | Fuel |

Select **2026 Field**. The ball source is a typed `Pose3d[]` in meters, using the
same blue-origin coordinates as the robot. It updates every 20 ms, including an
empty array when no balls remain. Expand `Sim/Fuel` for launched/scored/visible
counts and feed rate. `WindX MPS`, `WindY MPS`, and `WindZ MPS` accept field-frame
wind velocities on SmartDashboard; the default is still air.

## Physics

`FuelPhysics` integrates position, velocity, and angular velocity using RK4 with
steps no longer than 5 ms. It includes:

- Gravity and quadratic drag in all three axes, relative to wind.
- Magnus force along `spin cross air-relative velocity`, with spin-dependent lift
  capped at 0.35 and exponential aerodynamic spin decay.
- Launch speed and backspin from measured simulated wheel RPM, using the same
  wheel/hood geometry and coefficients as the aiming calculator.
- Inherited robot translation plus `omega cross release offset`, rotated into
  field coordinates, and inherited chassis yaw spin.
- Translational and rotational launch energy removed from the actual simulated
  flywheel, with a 0.60 contact-transfer efficiency assumption.
- Inelastic ground/wall/hub impacts, Coulomb contact friction that transfers spin
  into translation, rolling resistance, and equal-mass ball collisions with normal
  and friction impulses. Ball orientation is published as part of each pose.
- Scoring on downward entry through the hub opening with ball-radius clearance.

The old standalone scripted flywheel demo is no longer started by `Robot`.

## Model assumptions

Mass (0.215 kg), diameter (0.150 m), release height, hood angle, and aero coefficients
come from the existing shot model. Restitution 0.55, sliding friction 0.35,
rolling resistance 0.035, the 1-inch tunnel roller radius, feed spacing, and an
8-ball/second feed ceiling are explicit simulation assumptions. Measure these
before treating simulated accuracy or throughput as hardware validation.

Field contact geometry follows the existing flat arena: perimeter planes and
approximate square hub walls. Ramps, nets, detailed hub interiors, robot/ball
impacts, chassis recoil, and foam deformation are not modeled. Scored balls are
removed at entry. Visible balls expire after 45 seconds; at most 256 are retained,
independently of the unlimited preload, to bound desktop simulation work.

## Verification

Run `./gradlew test`. Tests cover the physics, stationary flight agreement with
the existing shot calculator, typed NetworkTables publication, enable/feed/reverse
gates, unlimited launches, inherited chassis velocity, and flywheel energy draw.
