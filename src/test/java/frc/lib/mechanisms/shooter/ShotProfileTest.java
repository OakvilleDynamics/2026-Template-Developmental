package frc.lib.mechanisms.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import frc.lib.mechanisms.shooter.ShotProfile.LookupEntry;

/**
 * ShotProfile: the shot table and pivot geometry handed to ShooterCalculator.
 *
 * <p>How rows are looked up (unsorted rows, hood-angle groups, extrapolation) is
 * ShooterCalculator's job and is tested in ShooterCalculatorTest.
 */
class ShotProfileTest {

    private static final double EPS = 1e-12;

    private static LookupEntry row(double distanceFt, double rpm) {
        return new LookupEntry("Hub", rpm, 60.0, distanceFt, 20.0, 0.5);
    }

    @Test
    void nullOrEmptyTableIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> new ShotProfile(null, 0, 0, 10));
        assertThrows(IllegalArgumentException.class, () -> new ShotProfile(new LookupEntry[0], 0, 0, 10));
    }

    @Test
    void duplicateRowsAreRejected() {
        // Same target, hood angle and distance with two RPMs: which one is right is ambiguous,
        // and extrapolating past such a pair divides by zero (B4).
        LookupEntry[] rows = {
            new LookupEntry("Hub", 3000, 60.0, 10, 0, 0.5),
            new LookupEntry("Hub", 3100, 60.0, 10, 0, 0.5),
            new LookupEntry("Hub", 4000, 60.0, 20, 0, 0.8),
        };
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
            () -> new ShotProfile(rows, 0, 0, 10));
        assertTrue(e.getMessage().contains("Hub"), "message should name the target: " + e.getMessage());
    }

    @Test
    void sameDistanceIsAllowedAcrossHoodAnglesAndTargets() {
        new ShotProfile(new LookupEntry[] {
            new LookupEntry("Hub",     3000, 60.0, 10, 0, 0.5),
            new LookupEntry("Hub",     2900, 55.0, 10, 0, 0.5),   // other hood angle
            new LookupEntry("Speaker", 3000, 60.0, 10, 0, 0.5),   // other target
        }, 0, 0, 10);
    }

    @Test
    void tableIsCopiedSoTheCallersArrayCantChangeIt() {
        LookupEntry[] rows = { row(8, 3000), row(12, 3500) };
        ShotProfile profile = new ShotProfile(rows, 0, 0, 10);

        LookupEntry first = rows[0];
        rows[0] = row(99, 9999);   // caller edits its array after building the profile

        assertSame(first, profile.table[0]);
        assertEquals(2, profile.table.length);
    }

    @Test
    void geometryAndSpeedWarningAreKept() {
        ShotProfile profile = new ShotProfile(new LookupEntry[] { row(8, 3000) }, -3.5, 6.0, 12.0);
        assertEquals(-3.5, profile.pivotOffsetXIn, EPS);
        assertEquals(6.0, profile.pivotOffsetYIn, EPS);
        assertEquals(12.0, profile.robotSpeedWarningFtS, EPS);
    }

    @Test
    void lookupEntryKeepsEveryColumn() {
        LookupEntry e = new LookupEntry("Speaker", 4100, 47.5, 14.0, 31.0, 0.62);
        assertEquals("Speaker", e.targetType);
        assertEquals(4100, e.rpm, EPS);
        assertEquals(47.5, e.hoodAngle, EPS);
        assertEquals(14.0, e.distance, EPS);
        assertEquals(31.0, e.xExitVelocity, EPS);
        assertEquals(0.62, e.timeOfFlight, EPS);
    }
}
