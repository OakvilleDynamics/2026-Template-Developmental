package frc.lib.testing;

import static org.junit.jupiter.api.Assertions.fail;

import edu.wpi.first.math.geometry.Rotation2d;

import frc.lib.util.Units;

/**
 * Assertions shared across tests that {@code org.junit.jupiter.api.Assertions} doesn't cover.
 */
public final class TestAsserts {

    private TestAsserts() {}

    /**
     * Asserts two angles in degrees point the same way, within a tolerance.
     *
     * <p>Wrap-aware: 180° equals −180°, and 359° is 2° from 1°. Use this instead of
     * {@code assertEquals} for any heading or steer angle, because a plain compare fails for
     * the same direction written two ways.
     *
     * @param expectedDeg expected angle, degrees, any range
     * @param actualDeg   actual angle, degrees, any range
     * @param tolDeg      allowed difference, degrees (≥ 0)
     */
    public static void assertAngleDegEquals(double expectedDeg, double actualDeg, double tolDeg) {
        assertAngleDegEquals(expectedDeg, actualDeg, tolDeg, null);
    }

    /**
     * Same as {@link #assertAngleDegEquals(double, double, double)}, with a message prefix.
     *
     * @param expectedDeg expected angle, degrees, any range
     * @param actualDeg   actual angle, degrees, any range
     * @param tolDeg      allowed difference, degrees (≥ 0)
     * @param message     prefix for the failure message, or null
     */
    public static void assertAngleDegEquals(double expectedDeg, double actualDeg, double tolDeg,
                                            String message) {
        String prefix = (message == null) ? "" : message + " ==> ";
        if (!Double.isFinite(expectedDeg) || !Double.isFinite(actualDeg)) {
            fail(prefix + "expected angle " + expectedDeg + "° but was " + actualDeg + "° (not finite)");
        }
        double diff = Units.normalizeAngleDeg(actualDeg - expectedDeg);
        if (Math.abs(diff) > tolDeg) {
            fail(String.format("%sexpected angle %.6f° but was %.6f° (off by %.6f°, tolerance %.6f°)",
                    prefix, expectedDeg, actualDeg, diff, tolDeg));
        }
    }

    /**
     * Asserts two rotations point the same way, within a tolerance in degrees.
     *
     * @param expected expected rotation
     * @param actual   actual rotation
     * @param tolDeg   allowed difference, degrees (≥ 0)
     */
    public static void assertRotationEquals(Rotation2d expected, Rotation2d actual, double tolDeg) {
        assertAngleDegEquals(expected.getDegrees(), actual.getDegrees(), tolDeg);
    }
}
