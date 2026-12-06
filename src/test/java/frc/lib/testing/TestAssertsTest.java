package frc.lib.testing;

import static frc.lib.testing.TestAsserts.assertAngleDegEquals;
import static frc.lib.testing.TestAsserts.assertRotationEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import org.opentest4j.AssertionFailedError;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * A test helper that passes when it shouldn't hides bugs in every test that uses it, so the
 * helpers get their own tests.
 */
class TestAssertsTest {

    @Test
    void sameDirectionWrittenTwoWaysPasses() {
        assertAngleDegEquals(180.0, -180.0, 1e-9);
        assertAngleDegEquals(0.0, 360.0, 1e-9);
        assertAngleDegEquals(-90.0, 270.0, 1e-9);
        assertAngleDegEquals(45.0, 45.0 + 720.0, 1e-9);
    }

    @Test
    void smallDifferenceAcrossTheWrapPasses() {
        assertAngleDegEquals(179.0, -179.0, 2.0 + 1e-9);   // 2° apart, not 358°
        assertAngleDegEquals(1.0, 359.0, 2.0 + 1e-9);
    }

    @Test
    void differenceOverToleranceFails() {
        assertThrows(AssertionFailedError.class, () -> assertAngleDegEquals(179.0, -179.0, 1.0));
        assertThrows(AssertionFailedError.class, () -> assertAngleDegEquals(0.0, 180.0, 1.0));
        assertThrows(AssertionFailedError.class, () -> assertAngleDegEquals(10.0, 10.5, 0.4));
    }

    @Test
    void nanOrInfinityFails() {
        assertThrows(AssertionFailedError.class, () -> assertAngleDegEquals(0.0, Double.NaN, 1.0));
        assertThrows(AssertionFailedError.class, () -> assertAngleDegEquals(Double.NaN, 0.0, 1.0));
        assertThrows(AssertionFailedError.class,
                () -> assertAngleDegEquals(0.0, Double.POSITIVE_INFINITY, 1.0));
    }

    @Test
    void rotationOverloadUsesTheSameRule() {
        assertRotationEquals(Rotation2d.fromDegrees(180.0), Rotation2d.fromDegrees(-180.0), 1e-9);
        assertThrows(AssertionFailedError.class,
                () -> assertRotationEquals(Rotation2d.kZero, Rotation2d.k180deg, 1.0));
    }
}
