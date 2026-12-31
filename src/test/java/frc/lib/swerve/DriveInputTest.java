package frc.lib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * DriveInput: the one value object every driver command passes into SwerveDrive.
 *
 * <p>It converts ft/s to m/s once, on construction. Expected values use the exact definition
 * 1 ft = 0.3048 m rather than {@code Units}, so a bug in {@code Units} can't hide here.
 */
class DriveInputTest {

    private static final double EPS = 1e-12;
    private static final double M_PER_FT = 0.3048;

    @Test
    void translationIsConvertedFromFeetToMetersPerSecond() {
        DriveInput in = new DriveInput(10.0, -4.0, 0.0);
        assertEquals(10.0 * M_PER_FT, in.getVxMps(), EPS);
        assertEquals(-4.0 * M_PER_FT, in.getVyMps(), EPS);
    }

    @Test
    void omegaIsPassedThroughInRadiansPerSecond() {
        assertEquals(-2.5, new DriveInput(0.0, 0.0, -2.5).getOmegaRadps(), EPS);
    }

    @Test
    void centerOfRotationIsKeptInMeters() {
        Translation2d cor = new Translation2d(0.35, -0.35);
        assertEquals(cor, new DriveInput(1.0, 1.0, 1.0, cor).getCenterOfRotation());
    }

    @Test
    void threeArgumentConstructorPivotsAtRobotCenter() {
        assertEquals(new Translation2d(), new DriveInput(1.0, 2.0, 3.0).getCenterOfRotation());
    }

    @Test
    void stoppedIsAllZeroAtRobotCenter() {
        DriveInput s = DriveInput.stopped();
        assertEquals(0.0, s.getVxMps(), EPS);
        assertEquals(0.0, s.getVyMps(), EPS);
        assertEquals(0.0, s.getOmegaRadps(), EPS);
        assertEquals(new Translation2d(), s.getCenterOfRotation());
    }

    @Test
    void feetPerSecondGettersReturnTheOriginalInput() {
        DriveInput in = new DriveInput(15.5, -0.25, 0.0);
        assertEquals(15.5, in.getVxFtps(), 1e-9);
        assertEquals(-0.25, in.getVyFtps(), 1e-9);
    }
}
