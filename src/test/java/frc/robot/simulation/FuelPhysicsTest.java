package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.ShotModelConstants;
import frc.robot.utility.shooting.FuelShotModel;
import frc.robot.utility.shooting.LaunchCalibration;
import frc.robot.utility.shooting.LaunchSpeedTuning;
import org.junit.jupiter.api.Test;

class FuelPhysicsTest {
    private static final Translation3d ZERO = Translation3d.kZero;

    @Test void freeFlightLosesEnergyAndFallsUnderGravity() {
        var physics = new FuelPhysics();
        var ball = physics.launch(new Translation3d(7, 2, 5), new Translation3d(8, 2, 0), ZERO);
        double energy = ball.energy();
        physics.step(0.1);
        assertTrue(ball.velocity().getX() < 8);
        assertTrue(ball.velocity().getY() < 2);
        assertEquals(-FuelPhysics.GRAVITY * 0.1, ball.velocity().getZ(), 0.03);
        assertTrue(ball.position().getZ() < 5);
        assertTrue(ball.energy() < energy);
    }

    @Test void reversingSpinReversesMagnusDeflectionAndSpinDecays() {
        var lift = new FuelPhysics();
        var drop = new FuelPhysics();
        var top = lift.launch(new Translation3d(7, 2, 5), new Translation3d(8, 0, 0),
            new Translation3d(0, -70, 0));
        var bottom = drop.launch(new Translation3d(7, 2, 5), new Translation3d(8, 0, 0),
            new Translation3d(0, 70, 0));
        lift.step(0.1);
        drop.step(0.1);
        assertTrue(top.position().getZ() > bottom.position().getZ());
        assertEquals(70 * Math.exp(-0.1 * 0.1), top.spin().getNorm(), 1e-8);

        var side = new FuelPhysics();
        var ball = side.launch(new Translation3d(7, 2, 5), new Translation3d(8, 0, 0),
            new Translation3d(0, 0, 70));
        side.step(0.1);
        assertTrue(ball.velocity().getY() > 0, "side spin must curve in the horizontal plane");
    }

    @Test void windActsOnRelativeAirVelocityInAllThreeAxes() {
        var physics = new FuelPhysics();
        physics.setWind(new Translation3d(4, -3, 2));
        var ball = physics.launch(new Translation3d(7, 2, 5), ZERO, ZERO);
        physics.step(0.1);
        assertTrue(ball.velocity().getX() > 0);
        assertTrue(ball.velocity().getY() < 0);
        assertTrue(ball.velocity().getZ() > -FuelPhysics.GRAVITY * 0.1);
    }

    @Test void groundImpactDissipatesEnergyAndConvertsSpinIntoSlidingMotion() {
        var physics = new FuelPhysics();
        var ball = physics.launch(new Translation3d(7, 2, FuelPhysics.RADIUS + 0.001),
            new Translation3d(0, 0, -3), new Translation3d(0, -50, 0));
        double energy = ball.energy();
        physics.step(0.005);
        assertEquals(FuelPhysics.RADIUS, ball.position().getZ(), 1e-9);
        assertTrue(ball.velocity().getZ() > 0);
        assertTrue(ball.velocity().getX() < 0, "backspin friction should pull the ball backward");
        assertTrue(ball.spin().getY() > -50);
        assertTrue(ball.energy() < energy);
    }

    @Test void rollingFrictionBringsBallToRestWithoutSinkingOrReversing() {
        var physics = new FuelPhysics();
        var ball = physics.launch(new Translation3d(7, 2, FuelPhysics.RADIUS),
            new Translation3d(1, 0, 0), new Translation3d(0, 1 / FuelPhysics.RADIUS, 0));
        double initialEnergy = ball.energy();
        for (int i = 0; i < 200; i++) physics.step(0.02);
        assertEquals(FuelPhysics.RADIUS, ball.position().getZ(), 1e-9);
        assertEquals(0, ball.velocity().getNorm(), 0.01);
        assertEquals(0, ball.spin().getNorm(), 0.1);
        assertTrue(ball.energy() < initialEnergy);
        assertTrue(ball.position().getX() >= 7);
    }

    @Test void perimeterAndHubRejectBallsAndScoringRequiresDescendingThroughOpening() {
        var physics = new FuelPhysics();
        var wall = physics.launch(new Translation3d(FuelPhysics.RADIUS + 0.001, 2, 0.3),
            new Translation3d(-3, 0, 0), ZERO);
        physics.step(0.005);
        assertTrue(wall.velocity().getX() > 0);
        assertTrue(wall.position().getX() >= FuelPhysics.RADIUS);

        double x = FieldConstants.BLUE_HUB_CENTER.getX(), y = FieldConstants.BLUE_HUB_CENTER.getY();
        var hub = physics.launch(new Translation3d(x - 47 * 0.0254 / 2 - FuelPhysics.RADIUS - 0.001, y, 0.5),
            new Translation3d(3, 0, 0), ZERO);
        physics.step(0.005);
        assertTrue(hub.velocity().getX() < 0);

        physics.launch(new Translation3d(x, y, ShotModelConstants.HUB_RIM_HEIGHT_METERS
            + FuelPhysics.RADIUS + 0.001), new Translation3d(0, 0, -2), ZERO);
        physics.step(0.005);
        assertEquals(1, physics.scored());
        physics.launch(new Translation3d(x, y, ShotModelConstants.HUB_RIM_HEIGHT_METERS
            + FuelPhysics.RADIUS - 0.001), new Translation3d(0, 0, 2), ZERO);
        physics.step(0.005);
        assertEquals(1, physics.scored());
    }

    @Test void sphereCollisionTransfersMomentumAndDoesNotCreateEnergy() {
        var physics = new FuelPhysics();
        var first = physics.launch(new Translation3d(7, 2, 5), new Translation3d(2, 0, 0), ZERO);
        var second = physics.launch(new Translation3d(7 + 2*FuelPhysics.RADIUS - 0.001, 2, 5), ZERO, ZERO);
        double energy = first.energy() + second.energy();
        physics.step(0.001);
        assertTrue(second.velocity().getX() > first.velocity().getX());
        assertEquals(2, first.velocity().getX() + second.velocity().getX(), 0.002);
        assertTrue(first.energy() + second.energy() < energy);
        assertTrue(first.position().getDistance(second.position()) >= 2*FuelPhysics.RADIUS - 1e-9);
    }

    @Test void stationaryFlightAgreesWithExistingShotCalculator() {
        var model = new FuelShotModel(LaunchCalibration.ideal());
        double rpm = 3000;
        var expected = model.flight(rpm);
        assertTrue(expected.reached());
        var launch = LaunchCalibration.ideal().at(rpm);
        double angle = Math.toRadians(ShotModelConstants.LAUNCH_ELEVATION_DEGREES);
        double speed = launch.speed() * LaunchSpeedTuning.DEFAULT_COEFFICIENT;
        var physics = new FuelPhysics();
        var ball = physics.launch(new Translation3d(6, 1, ShotModelConstants.RELEASE_HEIGHT_METERS),
            new Translation3d(speed*Math.cos(angle), 0, speed*Math.sin(angle)),
            new Translation3d(0, -launch.backspinRps()*2*Math.PI, 0));
        double plane = ShotModelConstants.HUB_RIM_HEIGHT_METERS + FuelPhysics.RADIUS;
        for (int i = 0; i < 800; i++) {
            double oldX = ball.position().getX(), oldZ = ball.position().getZ();
            physics.step(0.005);
            if (oldZ >= plane && ball.position().getZ() <= plane && ball.velocity().getZ() < 0) {
                double t = (oldZ-plane)/(oldZ-ball.position().getZ());
                assertEquals(expected.crossingX(), oldX + t*(ball.position().getX()-oldX) - 6, 1e-7);
                assertEquals(expected.time(), (i+t)*0.005, 1e-7);
                return;
            }
        }
        fail("Ball did not cross hub height on descent");
    }

    @Test void unlimitedPreloadDoesNotMeanUnboundedObjectsOrLifetime() {
        var physics = new FuelPhysics();
        for (int i = 0; i < FuelPhysics.MAX_BALLS + 10; i++)
            physics.launch(new Translation3d(7, 2, 5), ZERO, ZERO);
        assertEquals(FuelPhysics.MAX_BALLS, physics.balls().size());
        assertEquals(FuelPhysics.MAX_BALLS + 10, physics.launched());
        var expiring = new FuelPhysics();
        expiring.launch(new Translation3d(7, 2, FuelPhysics.RADIUS), ZERO, ZERO);
        for (int i = 0; i < 2260; i++) expiring.step(0.02);
        assertTrue(expiring.balls().isEmpty());
    }
}
