package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

/** Checks the CTRE-specific voltage equivalence of the initial migrated gains, before physical retuning. */
class SwerveGainMigrationTest {
  @Test void driveVoltageIsPreservedWhenMetersBecomeWheelRotations() throws Exception {
    var mapper = new ObjectMapper();
    var base = Path.of("src/main/deploy/swerve/falcon/modules");
    var gains = mapper.readTree(base.resolve("pidfproperties.json").toFile()).get("drive");
    var old = mapper.readTree(Path.of("legacy/2026/swerve-pidfproperties.json").toFile()).get("drive");
    var physical = mapper.readTree(base.resolve("physicalproperties.json").toFile());
    double circumference = physical.at("/gearing/drive/diameter").asDouble() * 0.0254 * Math.PI;
    for (double target : new double[]{-1, -0.3, 0.3, 1}) {
      double measured = target * 0.7, acceleration = target * 0.4;
      double oldVoltage = old.get("p").asDouble() * (target - measured)
          + Constants.DrivebaseConstants.kS * Math.signum(target)
          + Constants.DrivebaseConstants.kV * target + Constants.DrivebaseConstants.kA * acceleration;
      double newVoltage = gains.get("p").asDouble() * (target - measured) / circumference
          + gains.get("s").asDouble() * Math.signum(target)
          + gains.get("v").asDouble() * target / circumference
          + gains.get("a").asDouble() * acceleration / circumference;
      assertEquals(oldVoltage, newVoltage, 1e-10);
    }
  }
  @Test void steeringUsesTheSameMechanismRotationsAsTheOldTalonAdapter() throws Exception {
    var mapper = new ObjectMapper();
    var current = mapper.readTree(Path.of("src/main/deploy/swerve/falcon/modules/pidfproperties.json").toFile()).get("angle");
    var old = mapper.readTree(Path.of("legacy/2026/swerve-pidfproperties.json").toFile()).get("angle");
    assertTrue(current.get("p").asDouble() > 0);
    for (double error : new double[]{-0.25, -0.01, 0.01, 0.25}) {
      double rate = 0.1;
      assertEquals(old.get("p").asDouble() * error + old.get("d").asDouble() * rate,
          current.get("p").asDouble() * error + current.get("d").asDouble() * rate, 1e-10);
    }
  }
}
