# Systemcore 2027 migration branch

This checkout contains the full robot project ported to WPILib 2027 alpha8 and Phoenix 26.70.
Real deployments default to **read-only CAN inventory**, with a visible program heartbeat.
The drivetrain now defaults to Canivore. Full driving still requires compatible firmware and retuned 2027 gains.

See [Systemcore migration and diagnosis](docs/systemcore-2027.md) for deployment commands,
CAN addresses, validation results, and the remaining hardware checks.

---

**2026 Alpha Bot Code**

This is Team 6560's 2026 AlphaBot code.

Features:
 - TBD!

Visible shooting simulation: see [fuel simulation setup](docs/fuel-simulation.md)
and import [the AdvantageScope layout](docs/advantagescope-fuel-sim.json).
