package frc.lib.hardware.motor;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

import org.wpilib.hardware.bus.CANPort;

/**
 * MotorIOConfig: the immutable per-controller settings every IMotorIO is built from.
 *
 * <p>It is the only place gear ratio is validated ({@code MechanismConfig} passes its value
 * straight through), and {@code toBuilder()} is how follower configs are derived, so a field it
 * drops silently goes missing on every follower motor.
 *
 * <p>Field-by-field checks use reflection over every public field, so a field added later is
 * covered without editing this test.
 */
class MotorIOConfigTest {

    private static final double EPS = 1e-12;

    /** A config with every field set away from its default. */
    private static MotorIOConfig allNonDefault() {
        return MotorIOConfig.builder(17, MotorVendor.REV_SPARKFLEX)
            .withInverted(true)
            .withBrakeOnNeutral(false)
            .withGearRatio(12.5)
            .withGains(1, 2, 3, 4, 5, 6)
            .withSoftLimits(-0.25, 0.75)
            .withCurrentLimits(35, 55)
            .withRampRates(0.1, 0.2)
            .withMotionProfile(3, 6, 30)
            .withContinuousWrap(true)
            .withCanSignals(100, 2, true)
            .withNovaMotorType(MotorIOConfig.NovaMotorType.MINION)
            .withCanPort(CANPort.CAN_S2)
            .build();
    }

    private static MotorIOConfig defaults() {
        return MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX).build();
    }

    /** Every public instance field of MotorIOConfig. */
    private static List<Field> configFields() {
        List<Field> fields = new ArrayList<>();
        for (Field f : MotorIOConfig.class.getFields()) {
            if (!Modifier.isStatic(f.getModifiers())) fields.add(f);
        }
        return fields;
    }

    private static Object read(Field f, MotorIOConfig c) {
        try {
            return f.get(c);
        } catch (IllegalAccessException e) {
            throw new AssertionError(e);
        }
    }

    // ── Construction ──────────────────────────────────────────────────────────

    @Test
    void nullVendorIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> MotorIOConfig.builder(1, null));
    }

    @Test
    void defaultsMatchTheDocumentedValues() {
        MotorIOConfig c = defaults();
        assertFalse(c.inverted);
        assertTrue(c.brakeOnNeutral);
        assertEquals(1.0, c.gearRatio, EPS);
        assertArrayEquals(new double[] { 0, 0, 0, 0, 0, 0 },
                          new double[] { c.kP, c.kI, c.kD, c.kS, c.kV, c.kA }, EPS);
        assertTrue(Double.isNaN(c.softLimitReverseRot), "reverse soft limit disabled by default");
        assertTrue(Double.isNaN(c.softLimitForwardRot), "forward soft limit disabled by default");
        assertEquals(40.0, c.supplyCurrentLimitAmps, EPS);
        assertEquals(60.0, c.statorCurrentLimitAmps, EPS);
        assertEquals(0.0, c.openLoopRampSecs, EPS);
        assertEquals(0.0, c.closedLoopRampSecs, EPS);
        assertFalse(c.hasMotionProfile());
        assertFalse(c.continuousWrap);
        assertEquals(250.0, c.signalUpdateHz, EPS);
        assertEquals(4.0, c.tempSignalUpdateHz, EPS);
        assertFalse(c.optimizeCanUtilization);
        assertNull(c.novaMotorType);
    }

    // ── Gear ratio ────────────────────────────────────────────────────────────

    @Test
    void gearRatioZeroOrNegativeIsRejected() {
        MotorIOConfig.Builder b = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX);
        assertThrows(IllegalArgumentException.class, () -> b.withGearRatio(0.0));
        assertThrows(IllegalArgumentException.class, () -> b.withGearRatio(-10.0));
    }

    @Test
    void gearRatioNaNOrInfinityIsRejected() {
        // NaN would turn every position and setpoint into NaN; infinity pins position at 0.
        MotorIOConfig.Builder b = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX);
        assertThrows(IllegalArgumentException.class, () -> b.withGearRatio(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> b.withGearRatio(Double.POSITIVE_INFINITY));
    }

    @Test
    void gearRatioBelowOneIsAllowedForOverdrive() {
        assertEquals(0.5, MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withGearRatio(0.5).build().gearRatio, EPS);
    }

    // ── Gains ─────────────────────────────────────────────────────────────────

    @Test
    void fiveGainArrayDefaultsKaToZero() {
        MotorIOConfig c = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withGains(new double[] { 1, 2, 3, 4, 5 }).build();
        assertArrayEquals(new double[] { 1, 2, 3, 4, 5, 0 },
                          new double[] { c.kP, c.kI, c.kD, c.kS, c.kV, c.kA }, EPS);
    }

    @Test
    void sixGainArraySetsEveryGain() {
        MotorIOConfig c = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withGains(new double[] { 1, 2, 3, 4, 5, 6 }).build();
        assertArrayEquals(new double[] { 1, 2, 3, 4, 5, 6 },
                          new double[] { c.kP, c.kI, c.kD, c.kS, c.kV, c.kA }, EPS);
    }

    @Test
    void gainArrayOfTheWrongLengthIsRejected() {
        MotorIOConfig.Builder b = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX);
        assertThrows(IllegalArgumentException.class, () -> b.withGains((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> b.withGains(new double[] { 1, 2, 3, 4 }));
        assertThrows(IllegalArgumentException.class, () -> b.withGains(new double[] { 1, 2, 3, 4, 5, 6, 7 }));
    }

    // ── Soft limits and motion profile ────────────────────────────────────────

    @Test
    void oneSoftLimitCanBeSetAlone() {
        MotorIOConfig c = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withSoftLimits(Double.NaN, 2.0).build();
        assertTrue(Double.isNaN(c.softLimitReverseRot));
        assertEquals(2.0, c.softLimitForwardRot, EPS);
    }

    @Test
    void reverseSoftLimitAtOrAboveForwardIsRejected() {
        // Reverse above forward leaves no legal position: a TalonFX then blocks both directions.
        MotorIOConfig.Builder b = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX);
        assertThrows(IllegalArgumentException.class, () -> b.withSoftLimits(0.5, -0.5));
        assertThrows(IllegalArgumentException.class, () -> b.withSoftLimits(0.25, 0.25));
    }

    @Test
    void aDisabledSoftLimitIsNeverComparedWithTheOther() {
        MotorIOConfig.Builder b = MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX);
        b.withSoftLimits(5.0, Double.NaN);
        b.withSoftLimits(Double.NaN, -5.0);
        b.withSoftLimits(Double.NaN, Double.NaN);
    }

    @Test
    void motionProfileIsOnOnlyForPositiveCruiseVelocity() {
        assertFalse(MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withMotionProfile(0, 10, 0).build().hasMotionProfile());
        assertFalse(MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withMotionProfile(-1, 10, 0).build().hasMotionProfile());
        assertTrue(MotorIOConfig.builder(1, MotorVendor.CTRE_TALONFX)
            .withMotionProfile(0.01, 10, 0).build().hasMotionProfile());
    }

    // ── Copying ───────────────────────────────────────────────────────────────

    @Test
    void testFixtureSetsEveryFieldAwayFromItsDefault() {
        // Guards the toBuilder test below: if a new field is added and allNonDefault() doesn't
        // set it, toBuilder could drop that field and the copy test would still pass.
        MotorIOConfig def = defaults();
        MotorIOConfig all = allNonDefault();
        for (Field f : configFields()) {
            assertNotEquals(read(f, def), read(f, all),
                "allNonDefault() leaves '" + f.getName() + "' at its default; set it there");
        }
    }

    @Test
    void toBuilderCopiesEveryField() {
        MotorIOConfig src  = allNonDefault();
        MotorIOConfig copy = src.toBuilder().build();
        for (Field f : configFields()) {
            assertEquals(read(f, src), read(f, copy), "toBuilder() dropped '" + f.getName() + "'");
        }
    }

    @Test
    void withCanIdChangesOnlyTheCanId() {
        // How followers are derived from the leader config.
        MotorIOConfig src  = allNonDefault();
        MotorIOConfig copy = src.toBuilder().withCanId(42).build();
        assertEquals(42, copy.canId);
        for (Field f : configFields()) {
            if (f.getName().equals("canId")) continue;
            assertEquals(read(f, src), read(f, copy), "withCanId() changed '" + f.getName() + "'");
        }
    }

    @Test
    void toStringNamesVendorAndCanId() {
        MotorIOConfig c = MotorIOConfig.builder(23, MotorVendor.CTRE_TALONFX).build();
        assertEquals(MotorVendor.CTRE_TALONFX.displayName + " CAN 23", c.toString());
    }
}
