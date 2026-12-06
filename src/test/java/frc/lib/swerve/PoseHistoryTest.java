package frc.lib.swerve;

import static frc.lib.testing.TestAsserts.assertAngleDegEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * PoseHistory: the timestamped pose buffer behind {@code SwerveDrive.getPoseAtTime()}.
 *
 * <p>Game-piece vision asks where the robot was when a camera frame was captured, then
 * projects detections from that pose. A wrong pose here puts game pieces in the wrong place
 * on the field.
 *
 * <p>Timestamps follow a 50 Hz loop: 0.00, 0.02, 0.04, …
 */
class PoseHistoryTest {

    private static final double EPS = 1e-9;
    private static final double DT  = 0.02;

    private static Pose2d pose(double xM, double yM, double headingDeg) {
        return new Pose2d(xM, yM, Rotation2d.fromDegrees(headingDeg));
    }

    private static void assertPose(Pose2d expected, Pose2d actual) {
        assertEquals(expected.getX(), actual.getX(), EPS, "x");
        assertEquals(expected.getY(), actual.getY(), EPS, "y");
        assertAngleDegEquals(expected.getRotation().getDegrees(), actual.getRotation().getDegrees(), EPS,
                "heading");
    }

    // ── Construction and empty buffer ─────────────────────────────────────────

    @Test
    void capacityBelowTwoIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> new PoseHistory(1));
        assertThrows(IllegalArgumentException.class, () -> new PoseHistory(0));
    }

    @Test
    void emptyBufferReturnsEmpty() {
        assertFalse(new PoseHistory(4).getPoseAtTime(1.0).isPresent());
    }

    @Test
    void singleEntryIsReturnedForAnyTime() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(1, 2, 30), 1.0);
        assertPose(pose(1, 2, 30), h.getPoseAtTime(0.5).orElseThrow());
        assertPose(pose(1, 2, 30), h.getPoseAtTime(1.0).orElseThrow());
        assertPose(pose(1, 2, 30), h.getPoseAtTime(9.0).orElseThrow());
    }

    // ── Lookup inside the window ──────────────────────────────────────────────

    @Test
    void exactTimestampReturnsThatEntry() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(0, 0, 0), 0 * DT);
        h.add(pose(1, 0, 10), 1 * DT);
        h.add(pose(2, 0, 20), 2 * DT);
        assertPose(pose(0, 0, 0),  h.getPoseAtTime(0 * DT).orElseThrow());
        assertPose(pose(1, 0, 10), h.getPoseAtTime(1 * DT).orElseThrow());
        assertPose(pose(2, 0, 20), h.getPoseAtTime(2 * DT).orElseThrow());
    }

    @Test
    void betweenTwoEntriesInterpolatesPositionLinearly() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(1.0, 2.0, 0), 0.00);
        h.add(pose(2.0, 4.0, 0), 0.02);
        assertPose(pose(1.25, 2.5, 0), h.getPoseAtTime(0.005).orElseThrow());   // 25% of the way
    }

    @Test
    void betweenTwoEntriesInterpolatesHeading() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(0, 0, 10), 0.00);
        h.add(pose(0, 0, 30), 0.02);
        assertPose(pose(0, 0, 20), h.getPoseAtTime(0.01).orElseThrow());
    }

    // ── Heading across ±180° (bug B1) ─────────────────────────────────────────

    @Test
    void headingCrossingPlus180InterpolatesTheShortWay() {
        // Robot turning CCW through 180°: 179° → −179° is a 2° turn, so the midpoint is 180°.
        PoseHistory h = new PoseHistory(4);
        h.add(pose(0, 0, 179), 0.00);
        h.add(pose(0, 0, -179), 0.02);
        assertAngleDegEquals(180.0, h.getPoseAtTime(0.01).orElseThrow().getRotation().getDegrees(), EPS);
    }

    @Test
    void headingCrossingMinus180InterpolatesTheShortWay() {
        // Robot turning CW through 180°: −170° → 170° is a 20° turn; 25% of the way is −175°.
        PoseHistory h = new PoseHistory(4);
        h.add(pose(0, 0, -170), 0.00);
        h.add(pose(0, 0, 170), 0.02);
        assertAngleDegEquals(-175.0, h.getPoseAtTime(0.005).orElseThrow().getRotation().getDegrees(), EPS);
    }

    // ── Lookup outside the window ─────────────────────────────────────────────

    @Test
    void timeBeforeTheOldestEntryReturnsTheOldest() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(1, 0, 0), 1.00);
        h.add(pose(2, 0, 0), 1.02);
        assertPose(pose(1, 0, 0), h.getPoseAtTime(0.50).orElseThrow());
    }

    @Test
    void timeAfterTheNewestEntryReturnsTheNewest() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(1, 0, 0), 1.00);
        h.add(pose(2, 0, 0), 1.02);
        assertPose(pose(2, 0, 0), h.getPoseAtTime(5.00).orElseThrow());
    }

    // ── Ring buffer wrap ──────────────────────────────────────────────────────

    @Test
    void oldEntriesAreOverwrittenOnceFull() {
        // Six writes into four slots: t = 0.00 and 0.02 are gone, 0.04 … 0.10 remain.
        PoseHistory h = new PoseHistory(4);
        for (int i = 0; i < 6; i++) h.add(pose(i, 0, 0), i * DT);

        assertPose(pose(2, 0, 0), h.getPoseAtTime(0 * DT).orElseThrow());   // falls back to oldest kept
        assertPose(pose(5, 0, 0), h.getPoseAtTime(5 * DT).orElseThrow());
    }

    @Test
    void interpolationStillWorksAcrossTheWrapPoint() {
        // After 6 writes the head is at slot 2, so the newest pair (t = 0.08, 0.10) sits in
        // slots 0 and 1, read last. The bracket must still be found.
        PoseHistory h = new PoseHistory(4);
        for (int i = 0; i < 6; i++) h.add(pose(i, 0, 0), i * DT);
        assertPose(pose(4.5, 0, 0), h.getPoseAtTime(4.5 * DT).orElseThrow());
        assertPose(pose(3.5, 0, 0), h.getPoseAtTime(3.5 * DT).orElseThrow());
    }

    @Test
    void tenEntriesAt50HzInterpolateAFrame150MsOld() {
        // SwerveDrive uses 10 entries: they span 9 × 20 ms = 180 ms, so a slow ML frame
        // captured 150 ms ago is still interpolated rather than snapped to the oldest pose.
        PoseHistory h = new PoseHistory(10);
        for (int i = 0; i < 10; i++) h.add(pose(i, 0, 0), i * DT);   // x = 0 … 9 m, t = 0 … 0.18 s

        double now = 9 * DT;
        assertPose(pose(1.5, 0, 0), h.getPoseAtTime(now - 0.150).orElseThrow());
    }

    @Test
    void duplicateTimestampsDoNotProduceNaN() {
        PoseHistory h = new PoseHistory(4);
        h.add(pose(1, 1, 45), 1.0);
        h.add(pose(2, 2, 90), 1.0);
        Pose2d p = h.getPoseAtTime(1.0).orElseThrow();
        assertTrue(Double.isFinite(p.getX()) && Double.isFinite(p.getY())
                && Double.isFinite(p.getRotation().getRadians()), "pose must be finite, was " + p);
    }
}
