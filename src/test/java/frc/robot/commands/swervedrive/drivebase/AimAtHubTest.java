package frc.robot.commands.swervedrive.drivebase;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class AimAtHubTest {
    @Test void headingOffsetsOnlyMotionAcrossTheHubSightline() {
        var movingNorth = new ChassisSpeeds(0, 1, 0);
        assertEquals(-Math.atan2(0.5, 4), AimAtHub.hubHeading(4, 0, movingNorth, 0.5), 1e-9);
        assertEquals(Math.PI / 2, AimAtHub.hubHeading(0, 4, movingNorth, 0.5), 1e-9);
        assertEquals(Math.PI / 2 + Math.atan2(0.5, 4),
            AimAtHub.hubHeading(0, 4, new ChassisSpeeds(1, 0, 0), 0.5), 1e-9);
        assertEquals(0, AimAtHub.hubHeading(4, 0, movingNorth, Double.NaN), 1e-9);
    }

    @Test void releaseAlignmentUsesActualErrorAndMeasuredTurnRate() {
        assertTrue(AimAtHub.isSettled(Math.toRadians(1), Math.toRadians(4)));
        assertTrue(AimAtHub.isSettled(Math.toRadians(-1), Math.toRadians(-4)));
        assertTrue(AimAtHub.isSettled(Math.toRadians(10), 0));
        assertTrue(AimAtHub.isSettled(Math.toRadians(-10), 0));
        assertFalse(AimAtHub.isSettled(Math.toRadians(10.1), 0));
        assertFalse(AimAtHub.isSettled(Math.toRadians(-10.1), 0));
        assertFalse(AimAtHub.isSettled(0, Math.toRadians(6)));
        assertFalse(AimAtHub.isSettled(Double.NaN, 0));
        assertFalse(AimAtHub.isSettled(0, Double.NaN));
    }
    @Test void acquiredAlignmentSurvivesTurnRateNoiseButStillRequiresInitialSettling() {
        double tolerance = Math.toRadians(20);
        assertFalse(AimAtHub.isSettled(0, Math.toRadians(6), tolerance, false));
        boolean aligned = AimAtHub.isSettled(0, Math.toRadians(4), tolerance, false);
        assertTrue(aligned);
        for (double speed : new double[] {5.1, -5.5, 4.9, 6, -7.9}) {
            aligned = AimAtHub.isSettled(0, Math.toRadians(speed), tolerance, aligned);
            assertTrue(aligned, "Small turn-rate noise should not restart the feed dwell");
        }
        aligned = AimAtHub.isSettled(0, Math.toRadians(8.1), tolerance, aligned);
        assertFalse(aligned);
        assertFalse(AimAtHub.isSettled(0, Math.toRadians(6), tolerance, aligned));
        assertTrue(AimAtHub.isSettled(0, Math.toRadians(4), tolerance, aligned));
    }

    @Test void heldAlignmentStillDropsImmediatelyForBadHeadingOrFeedback() {
        double tolerance = Math.toRadians(20);
        assertFalse(AimAtHub.isSettled(Math.toRadians(20.1), 0, tolerance, true));
        assertFalse(AimAtHub.isSettled(Math.toRadians(-20.1), 0, tolerance, true));
        assertFalse(AimAtHub.isSettled(0, Math.toRadians(-8.1), tolerance, true));
        assertFalse(AimAtHub.isSettled(Double.NaN, 0, tolerance, true));
        assertFalse(AimAtHub.isSettled(0, Double.NaN, tolerance, true));
        // Passing applies its own heading limit through the same stateful gate.
        assertFalse(AimAtHub.isSettled(Math.toRadians(11), 0, Math.toRadians(10), true));
    }

    @Test void toleranceKeepsTheSidewaysMissConstantAndIsClamped() {
        // 0.25 m sideways allowance: atan(0.25 / d) between 2 and 10 degrees.
        assertEquals(Math.atan(0.25 / 2), AimAtHub.hubTolerance(2), 1e-12);
        assertEquals(Math.toDegrees(Math.atan(0.25 / 4)), Math.toDegrees(AimAtHub.hubTolerance(4)), 1e-9);
        assertEquals(Math.toRadians(10), AimAtHub.hubTolerance(1.0), 1e-12);
        assertEquals(Math.toRadians(2), AimAtHub.hubTolerance(8.0), 1e-12);
        assertEquals(Math.toRadians(2), AimAtHub.hubTolerance(0), 1e-12);
        assertEquals(Math.toRadians(2), AimAtHub.hubTolerance(Double.NaN), 1e-12);
        assertTrue(AimAtHub.hubTolerance(4) < AimAtHub.hubTolerance(2));
    }

    @Test void aimDistanceIsTheShooterFrameDistanceToTheLeadPoint() {
        var still = new ChassisSpeeds();
        assertEquals(5, AimAtHub.aimDistance(3, 4, still, 0.8), 1e-12);
        assertEquals(5, AimAtHub.aimDistance(3, 4, new ChassisSpeeds(1, 1, 0), 0), 1e-12);
        // Driving 1 m/s toward a hub 4 m away for 0.5 s leaves 3.5 m for the shooter.
        assertEquals(3.5, AimAtHub.aimDistance(4, 0, new ChassisSpeeds(1, 0, 0), 0.5), 1e-12);
        // Pure sideways motion lengthens the shooter-frame distance.
        assertEquals(Math.hypot(4, 0.5), AimAtHub.aimDistance(4, 0, new ChassisSpeeds(0, 1, 0), 0.5), 1e-12);
    }
}
