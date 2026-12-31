package frc.lib.swerve;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import frc.lib.hardware.encoder.IAbsoluteEncoderIO;
import frc.lib.hardware.encoder.ThriftyAnalogEncoder;
import frc.lib.hardware.motor.FakeMotorIO;
import frc.lib.hardware.motor.MotorIOConfig;
import frc.lib.hardware.motor.MotorVendor;
import frc.lib.swerve.SwerveHardware.AbsoluteEncoderType;
import frc.lib.swerve.SwerveHardware.DriveMotorType;
import frc.lib.swerve.SwerveHardware.SteerMotorType;
import frc.lib.testing.HalExtension;

/**
 * SwerveHardware: maps a motor or encoder TYPE to its controller vendor, current limits, and
 * control settings.
 *
 * <p>Expected values are the tables in SwerveHardware's own Javadoc, so these tests also keep
 * the docs and the code in agreement. Each table is checked against every enum value: adding a
 * motor type without adding its expected row here fails the test.
 */
@ExtendWith(HalExtension.class)
class SwerveHardwareTest {

    private static final double EPS = 1e-12;
    private static final double[] PID = { 1, 2, 3, 4, 5, 6 };

    /** Expected vendor, supply limit, stator limit (CTRE only; NaN = not checked). */
    private record Limits(MotorVendor vendor, double supplyAmps, double statorAmps) {}

    private static final Map<DriveMotorType, Limits> DRIVE = Map.of(
        DriveMotorType.KRAKEN_X60,  new Limits(MotorVendor.CTRE_TALONFX,    60, 80),
        DriveMotorType.KRAKEN_X44,  new Limits(MotorVendor.CTRE_TALONFX,    40, 60),
        DriveMotorType.NEO_VORTEX,  new Limits(MotorVendor.REV_SPARKFLEX,   60, Double.NaN),
        DriveMotorType.NEO,         new Limits(MotorVendor.REV_SPARKMAX,    50, Double.NaN),
        DriveMotorType.NOVA_PULSAR, new Limits(MotorVendor.THRIFTYBOT_NOVA, 60, Double.NaN));

    private static final Map<SteerMotorType, Limits> STEER = Map.of(
        SteerMotorType.KRAKEN_X60, new Limits(MotorVendor.CTRE_TALONFX,    40, 60),
        SteerMotorType.KRAKEN_X44, new Limits(MotorVendor.CTRE_TALONFX,    30, 40),
        SteerMotorType.MINION,     new Limits(MotorVendor.CTRE_TALONFX,    30, 40),
        SteerMotorType.NOVA,       new Limits(MotorVendor.THRIFTYBOT_NOVA, 30, Double.NaN),
        SteerMotorType.NEO_VORTEX, new Limits(MotorVendor.REV_SPARKFLEX,   30, Double.NaN),
        SteerMotorType.NEO,        new Limits(MotorVendor.REV_SPARKMAX,    25, Double.NaN),
        SteerMotorType.NEO_550,    new Limits(MotorVendor.REV_SPARKMAX,    20, Double.NaN));

    private static void assertLimits(Limits expected, MotorIOConfig c) {
        assertEquals(expected.vendor(), c.vendor, "vendor");
        assertEquals(expected.supplyAmps(), c.supplyCurrentLimitAmps, EPS, "supply amps");
        if (!Double.isNaN(expected.statorAmps())) {
            assertEquals(expected.statorAmps(), c.statorCurrentLimitAmps, EPS, "stator amps");
        }
    }

    // ── Drive motors ──────────────────────────────────────────────────────────

    @ParameterizedTest
    @EnumSource(DriveMotorType.class)
    void driveTypeMapsToItsDocumentedVendorAndLimits(DriveMotorType type) {
        Limits expected = DRIVE.get(type);
        assertNotNull(expected, "no expected row for " + type + "; add it to DRIVE");
        assertLimits(expected, SwerveHardware.driveMotorConfig(type, 1, false, PID, 6.75).build());
    }

    @ParameterizedTest
    @EnumSource(DriveMotorType.class)
    void driveConfigCarriesTheCallersSettings(DriveMotorType type) {
        MotorIOConfig c = SwerveHardware.driveMotorConfig(type, 11, true, PID, 6.75).build();
        assertEquals(11, c.canId);
        assertTrue(c.inverted);
        assertTrue(c.brakeOnNeutral);
        assertEquals(6.75, c.gearRatio, EPS);
        assertArrayEquals(PID, new double[] { c.kP, c.kI, c.kD, c.kS, c.kV, c.kA }, EPS);
        assertFalse(c.continuousWrap, "drive wheels must not wrap position");
    }

    @ParameterizedTest
    @EnumSource(value = DriveMotorType.class, names = "NOVA_PULSAR", mode = EnumSource.Mode.EXCLUDE)
    void driveRampsAreSetExceptOnNova(DriveMotorType type) {
        MotorIOConfig c = SwerveHardware.driveMotorConfig(type, 1, false, PID, 6.75).build();
        assertEquals(0.1, c.openLoopRampSecs, EPS);
        assertEquals(0.02, c.closedLoopRampSecs, EPS);
    }

    @Test
    void novaDriveHasNoRamps() {
        MotorIOConfig c = SwerveHardware.driveMotorConfig(DriveMotorType.NOVA_PULSAR, 1, false, PID, 6.75).build();
        assertEquals(0.0, c.openLoopRampSecs, EPS);
        assertEquals(0.0, c.closedLoopRampSecs, EPS);
    }

    // ── Steer motors ──────────────────────────────────────────────────────────

    @ParameterizedTest
    @EnumSource(SteerMotorType.class)
    void steerTypeMapsToItsDocumentedVendorAndLimits(SteerMotorType type) {
        Limits expected = STEER.get(type);
        assertNotNull(expected, "no expected row for " + type + "; add it to STEER");
        assertLimits(expected, SwerveHardware.steerMotorConfig(type, 1, false, PID, 24.0).build());
    }

    @ParameterizedTest
    @EnumSource(SteerMotorType.class)
    void steerConfigWrapsAndCarriesTheCallersSettings(SteerMotorType type) {
        MotorIOConfig c = SwerveHardware.steerMotorConfig(type, 12, true, PID, 24.0).build();
        assertEquals(12, c.canId);
        assertTrue(c.inverted);
        assertTrue(c.brakeOnNeutral);
        assertEquals(24.0, c.gearRatio, EPS);
        assertTrue(c.continuousWrap, "steer must take the shortest path across ±0.5 rot");
        assertEquals(0.0, c.closedLoopRampSecs, EPS, "a ramp on steer position would lag every turn");
    }

    @ParameterizedTest
    @EnumSource(SteerMotorType.class)
    void onlyNovaSteerChecksForAMinion(SteerMotorType type) {
        MotorIOConfig c = SwerveHardware.steerMotorConfig(type, 1, false, PID, 24.0).build();
        if (type == SteerMotorType.NOVA) {
            assertEquals(MotorIOConfig.NovaMotorType.MINION, c.novaMotorType);
        } else {
            assertNull(c.novaMotorType);
        }
    }

    // ── Absolute encoders ─────────────────────────────────────────────────────

    @Test
    void thriftyAnalogBuildsAThriftyEncoder() {
        IAbsoluteEncoderIO enc = SwerveHardware.buildEncoder(
            AbsoluteEncoderType.THRIFTY_ANALOG, FakeMotorIO.withId(1), 3, -1, 0.25, true);
        try {
            assertInstanceOf(ThriftyAnalogEncoder.class, enc);
        } finally {
            ((ThriftyAnalogEncoder) enc).close();
        }
    }

    @ParameterizedTest
    @EnumSource(value = AbsoluteEncoderType.class, names = "THRIFTY_ANALOG", mode = EnumSource.Mode.EXCLUDE)
    void inversionIsRejectedForEncodersThatDontSupportIt(AbsoluteEncoderType type) {
        assertThrows(IllegalArgumentException.class, () -> SwerveHardware.buildEncoder(
            type, FakeMotorIO.withId(1), 0, 9, 0.0, true));
    }

    @Test
    void throughBoreRejectsANonRevSteerMotor() {
        // The Through Bore is read through a SparkMax/SparkFlex data port.
        assertThrows(IllegalArgumentException.class, () -> SwerveHardware.buildEncoder(
            AbsoluteEncoderType.REV_THROUGH_BORE, FakeMotorIO.withId(1), 0, 9, 0.0, false));
    }

    // CTRE_CANCODER is not built here: constructing a CANcoder starts Phoenix simulation in the
    // test JVM. Covered later with vendor sim (docs/TESTING_PLAN.md, Phase 3 vendor wrapper checks).
}
