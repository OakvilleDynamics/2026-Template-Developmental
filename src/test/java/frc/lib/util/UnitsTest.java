package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.function.DoubleUnaryOperator;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Every English ↔ SI conversion matches its definition and round-trips, and angle
 * normalization lands in (-180°, 180°].
 *
 * <p>Expected values are built from the exact definitions (1 in = 0.0254 m,
 * 1 lb = 0.45359237 kg, standard gravity 9.80665 m/s²), not copied from Units.
 */
class UnitsTest {

    private static final double EPS = 1e-9;
    private static final double INCH_M = 0.0254;
    private static final double POUND_KG = 0.45359237;
    private static final double GRAVITY_MPS2 = 9.80665;
    /** Units rounds its mass, inertia and torque factors to 6 digits. */
    private static final double ROUNDED_FACTOR_TOL = 1e-5;

    @Test
    void lengthConversions() {
        assertEquals(0.0254, Units.inchesToMeters(1.0), EPS);
        assertEquals(0.3048, Units.feetToMeters(1.0), EPS);
        assertEquals(12.0, Units.metersToInches(Units.feetToMeters(1.0)), EPS);
        assertEquals(7.5, Units.metersToFeet(Units.feetToMeters(7.5)), EPS);
        assertEquals(Units.feetToMeters(3.0), Units.fieldFeetToMeters(3.0), EPS);
    }

    @Test
    void speedAndAccelUseTwelveInchesPerFoot() {
        assertEquals(12 * INCH_M, Units.ftpsToMps(1.0), EPS);
        assertEquals(12 * INCH_M, Units.ftps2ToMps2(1.0), EPS);
    }

    @Test
    void angleConversions() {
        assertEquals(Math.PI, Units.degToRad(180.0), EPS);
        assertEquals(-90.0, Units.radToDeg(-Math.PI / 2), EPS);
    }

    @Test
    void massInertiaTorqueMatchTheirDefinitions() {
        assertRelative(POUND_KG, Units.lbsToKg(1.0));
        assertRelative(POUND_KG * INCH_M * INCH_M, Units.lbIn2ToKgM2(1.0));
        assertRelative(POUND_KG * GRAVITY_MPS2 * INCH_M, Units.lbInToNm(1.0));
    }

    private static void assertRelative(double expected, double actual) {
        assertEquals(expected, actual, expected * ROUNDED_FACTOR_TOL);
    }

    @ParameterizedTest
    @ValueSource(doubles = { 0.0, 1.0, -7.5, 1e-6, 1e6 })
    void everyConversionWithAnInverseRoundTrips(double value) {
        assertRoundTrips(value, Units::inchesToMeters, Units::metersToInches);
        assertRoundTrips(value, Units::feetToMeters, Units::metersToFeet);
        assertRoundTrips(value, Units::fieldFeetToMeters, Units::metersToFeet);
        assertRoundTrips(value, Units::ftpsToMps, Units::mpsToFtps);
        assertRoundTrips(value, Units::ftps2ToMps2, Units::mps2ToFtps2);
        assertRoundTrips(value, Units::degToRad, Units::radToDeg);
    }

    private static void assertRoundTrips(double value, DoubleUnaryOperator to,
                                         DoubleUnaryOperator back) {
        double tol = Math.max(1.0, Math.abs(value)) * 1e-12;
        assertEquals(value, back.applyAsDouble(to.applyAsDouble(value)), tol);
        assertEquals(value, to.applyAsDouble(back.applyAsDouble(value)), tol);
    }

    @ParameterizedTest
    @CsvSource({
        // Half turns always come back as +180, never −180
        "180, 180", "-180, 180", "540, 180", "-540, 180",
        // Whole turns
        "0, 0", "360, 0", "-360, 0", "720, 0", "-3600, 0",
        // Either side of the wrap
        "179.999, 179.999", "180.001, -179.999", "-179.999, -179.999", "-180.001, 179.999",
        // Ordinary angles
        "190, -170", "270, -90", "-270, 90", "45, 45"
    })
    void normalizeAngleDeg(double input, double expected) {
        assertEquals(expected, Units.normalizeAngleDeg(input), EPS);
    }

    @Test
    void normalizedAngleIsInRangeAndPointsTheSameWay() {
        for (double deg = -1080.0; deg <= 1080.0; deg += 0.25) {
            double n = Units.normalizeAngleDeg(deg);
            assertTrue(n > -180.0 && n <= 180.0, deg + "° normalized to " + n + "°");
            assertEquals(0.0, Math.IEEEremainder(n - deg, 360.0), EPS, deg + "°");
        }
    }

    @Test
    void theClosestAnglesToTheWrapStayInRange() {
        for (double deg : new double[] { Math.nextUp(180.0), Math.nextDown(180.0),
                                         Math.nextUp(-180.0), Math.nextDown(-180.0) }) {
            double n = Units.normalizeAngleDeg(deg);
            assertTrue(n > -180.0 && n <= 180.0, deg + "° normalized to " + n + "°");
        }
    }

    @ParameterizedTest
    @ValueSource(doubles = { Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY })
    void normalizingANonFiniteAngleGivesNaNWithoutThrowing(double deg) {
        assertTrue(Double.isNaN(Units.normalizeAngleDeg(deg)));
    }
}
