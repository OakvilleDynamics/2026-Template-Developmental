package frc.lib.mechanisms.shooter;

import static frc.lib.testing.TestAsserts.assertAngleDegEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import frc.lib.control.MechanismConfig;
import frc.lib.hardware.motor.MotorVendor;
import frc.lib.mechanisms.shooter.ShooterCalculator.ShooterOutput;
import frc.lib.mechanisms.shooter.ShooterCalculator.ShooterWarning;
import frc.lib.mechanisms.shooter.ShotProfile.LookupEntry;

/**
 * Pure-math checks of the static-shot path, table interpolation, heading
 * bounds and turret limit warnings. Uses its own small table (pivot at robot
 * center) so results do not change when the robot's shot table is tuned.
 *
 * <p>Replaces the old ShooterCalculator.main() smoke test.
 */
class ShooterCalculatorTest {

    private static final double EPS = 1e-9;

    /** Two hood-angle groups; rows deliberately unsorted. */
    private static final ShotProfile PROFILE = new ShotProfile(new LookupEntry[]{
        new LookupEntry("Hub", 3750, 58.0, 16, 0, 0.0),
        new LookupEntry("Hub", 2750, 58.0,  8, 0, 0.0),
        new LookupEntry("Hub", 3250, 58.0, 12, 0, 0.0),
        new LookupEntry("Hub", 3000, 62.0,  8, 0, 0.0),
        new LookupEntry("Hub", 2500, 62.0,  4, 0, 0.0),
    }, 0.0, 0.0, 10.0);

    /** Turret soft/hard limits ±90°. */
    private static ShooterCalculator calc() {
        return new ShooterCalculator(PROFILE, 50, 3, -90, 90, -90, 90);
    }

    /** Robot on the field +X axis at {@code distanceFt}, facing the target at the origin. */
    private static ShooterOutput shotFrom(double distanceFt) {
        return calc().calculateStaticShot("Hub", 0, 0, distanceFt, 0, 180);
    }

    /** Static shot from {@code distanceFt} using any profile (turret limits ±90°). */
    private static ShooterOutput shotFrom(ShotProfile profile, double distanceFt) {
        return new ShooterCalculator(profile, 50, 3, -90, 90, -90, 90)
            .calculateStaticShot("Hub", 0, 0, distanceFt, 0, 180);
    }

    private static void assertFiniteAndFlaggedOutOfRange(ShooterOutput out) {
        assertTrue(Double.isFinite(out.rpm), "rpm must be finite, was " + out.rpm);
        assertTrue(Double.isFinite(out.hoodAngle), "hood angle must be finite, was " + out.hoodAngle);
        assertTrue(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE),
            "should warn DISTANCE_OUT_OF_TABLE_RANGE, warnings were " + out.warnings);
    }

    // ── Degenerate tables (bug B4) ────────────────────────────────────────────
    // Duplicate rows (same target, hood angle, distance) are rejected by ShotProfile itself;
    // see ShotProfileTest.duplicateRowsAreRejected.

    @Test
    void singleRowTableNeverReturnsNaN() {
        // Every hood group needs two rows to interpolate; with one row, every group is skipped.
        ShotProfile oneRow = new ShotProfile(new LookupEntry[] {
            new LookupEntry("Hub", 3000, 60.0, 10, 0, 0.5),
        }, 0.0, 0.0, 10.0);
        ShooterOutput out = shotFrom(oneRow, 12.0);
        assertFiniteAndFlaggedOutOfRange(out);
        assertEquals(3000, out.rpm, EPS);        // holds the nearest (only) row
        assertEquals(60.0, out.hoodAngle, EPS);
    }

    @Test
    void singleRowPerHoodGroupHoldsTheNearestRow() {
        // Two rows, but each in its own hood group, so neither group can interpolate.
        ShotProfile twoGroups = new ShotProfile(new LookupEntry[] {
            new LookupEntry("Hub", 3000, 60.0, 10, 0, 0.5),
            new LookupEntry("Hub", 3600, 50.0, 16, 0, 0.7),
        }, 0.0, 0.0, 10.0);
        ShooterOutput out = shotFrom(twoGroups, 14.0);   // 2 ft from the 16 ft row, 4 ft from 10
        assertFiniteAndFlaggedOutOfRange(out);
        assertEquals(3600, out.rpm, EPS);
        assertEquals(50.0, out.hoodAngle, EPS);
    }

    // ── Hood-group choice (Q3) ────────────────────────────────────────────────
    // Each hood group is scored by how far the distance is from its nearest measured row,
    // doubled when the group has to extrapolate. Lowest score wins.

    private static LookupEntry hub(double hoodDeg, double distanceFt, double rpm) {
        return new LookupEntry("Hub", rpm, hoodDeg, distanceFt, 0, 0.0);
    }

    @Test
    void tightBracketBeatsAWideOneCenteredOnTheDistance() {
        // 30° brackets 12 ft at its midpoint, 10 ft from either row; 40° is 1 ft from a row.
        ShotProfile p = new ShotProfile(new LookupEntry[] {
            hub(30, 2, 2000), hub(30, 22, 4000),
            hub(40, 11, 3000), hub(40, 15, 3400),
        }, 0, 0, 10);
        ShooterOutput out = shotFrom(p, 12.0);
        assertEquals(40.0, out.hoodAngle, EPS);
        assertEquals(3100, out.rpm, EPS);
        assertFalse(out.hasWarnings());
    }

    @Test
    void shortExtrapolationBeatsAWideInterpolation() {
        // 21 ft: 30° interpolates 4 ft from its 25 ft row (score 4); 40° extrapolates 1 ft
        // past its 20 ft row (score 1 × 2 = 2).
        ShotProfile p = new ShotProfile(new LookupEntry[] {
            hub(30, 5, 2000), hub(30, 25, 4000),
            hub(40, 18, 3000), hub(40, 20, 3200),
        }, 0, 0, 10);
        ShooterOutput out = shotFrom(p, 21.0);
        assertEquals(40.0, out.hoodAngle, EPS);
        assertEquals(3300, out.rpm, EPS);
        // 21 ft is inside the table (the 30° group brackets it), so no out-of-range warning
        assertFalse(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void longExtrapolationLosesToAnInterpolation() {
        // 23 ft: 30° interpolates 2 ft from its 25 ft row (score 2); 40° extrapolates 3 ft
        // past 20 ft (score 6).
        ShotProfile p = new ShotProfile(new LookupEntry[] {
            hub(30, 5, 2000), hub(30, 25, 4000),
            hub(40, 18, 3000), hub(40, 20, 3200),
        }, 0, 0, 10);
        ShooterOutput out = shotFrom(p, 23.0);
        assertEquals(30.0, out.hoodAngle, EPS);
        assertEquals(3800, out.rpm, EPS);
        assertFalse(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void tiedScoreGoesToTheInterpolatingGroup() {
        // 20 ft: 30° interpolates 2 ft from its 18 ft row (score 2); 40° extrapolates 1 ft
        // past 19 ft (score 1 × 2 = 2).
        ShotProfile p = new ShotProfile(new LookupEntry[] {
            hub(40, 15, 3000), hub(40, 19, 3400),
            hub(30, 18, 2000), hub(30, 40, 4200),
        }, 0, 0, 10);
        ShooterOutput out = shotFrom(p, 20.0);
        assertEquals(30.0, out.hoodAngle, EPS);
        assertEquals(2200, out.rpm, EPS);
    }

    @Test
    void tiedInterpolatingGroupsGoToTheLowestHoodAngle() {
        // 12 ft is 2 ft from a row in both groups; table order must not decide.
        ShotProfile p = new ShotProfile(new LookupEntry[] {
            hub(40, 10, 3000), hub(40, 20, 4000),
            hub(30, 10, 2000), hub(30, 14, 2400),
        }, 0, 0, 10);
        ShooterOutput out = shotFrom(p, 12.0);
        assertEquals(30.0, out.hoodAngle, EPS);
        assertEquals(2200, out.rpm, EPS);
    }

    @Test
    void exactDistanceUsesTableRowAndLowestHoodAngle() {
        ShooterOutput out = shotFrom(8.0);           // 8 ft exists in both groups
        assertEquals(2750, out.rpm, EPS);
        assertEquals(58.0, out.hoodAngle, EPS);
        assertFalse(out.hasWarnings());
    }

    @Test
    void interpolatesWithinBestFittingGroup() {
        ShooterOutput out = shotFrom(14.0);
        assertEquals(3500, out.rpm, EPS);
        assertEquals(58.0, out.hoodAngle, EPS);
        assertFalse(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void extrapolatesBeyondTableAndWarns() {
        ShooterOutput out = shotFrom(20.0);
        assertEquals(4250, out.rpm, EPS);            // 12→16 slope extended to 20
        assertTrue(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void headingsPointFromPivotToTarget() {
        ShooterOutput out = shotFrom(12.0);
        assertEquals(180.0, out.shooterHeadingFieldDeg, EPS);
        assertEquals(0.0, out.shooterHeadingRobotDeg, EPS);
        assertEquals(0.0, out.turretAngleRobotDeg, EPS);
    }

    @Test
    void unknownTargetReturnsEmptyOutputWithWarning() {
        ShooterOutput out = calc().calculateStaticShot("Speaker", 0, 0, 10, 0, 180);
        assertTrue(out.warnings.contains(ShooterWarning.UNKNOWN_TARGET_TYPE));
        assertEquals(0.0, out.rpm, EPS);
    }

    @Test
    void turretBeyondSoftLimitWarns() {
        // Facing away from the target → turret would need 180°
        ShooterOutput out = calc().calculateStaticShot("Hub", 0, 0, 12, 0, 0);
        assertTrue(out.warnings.contains(ShooterWarning.TURRET_ANGLE_EXCEEDS_LIMITS));
        assertFalse(out.isHeadingInBounds(0.0));
    }

    @Test
    void headingBoundsWrapAcross180() {
        // Aim at 180° with ±90° turret → valid robot headings [90°, -90°] through 180°
        ShooterOutput out = shotFrom(12.0);
        assertEquals(90.0, out.headingBoundsDeg[0], EPS);
        assertEquals(-90.0, out.headingBoundsDeg[1], EPS);
        assertTrue(out.isHeadingInBounds(180.0));
        assertTrue(out.isHeadingInBounds(-135.0));
        assertTrue(out.isHeadingInBounds(90.0));
        assertFalse(out.isHeadingInBounds(0.0));
    }

    @Test
    void isInArcHandlesBothWindowShapes() {
        assertTrue(ShooterOutput.isInArc(10, -20, 20));
        assertFalse(ShooterOutput.isInArc(30, -20, 20));
        assertTrue(ShooterOutput.isInArc(175, 150, -160));
        assertTrue(ShooterOutput.isInArc(-170, 150, -160));
        assertFalse(ShooterOutput.isInArc(0, 150, -160));
    }

    @Test
    void swerveAsTurretBoundsCollapseToAimHeading() {
        ShooterCalculator noTurret = new ShooterCalculator(PROFILE, 50, 3, 0, 0, 0, 0);
        ShooterOutput out = noTurret.calculateStaticShot("Hub", 0, 0, 0, 12, -90);
        assertEquals(-90.0, out.headingBoundsDeg[0], EPS);
        assertEquals(-90.0, out.headingBoundsDeg[1], EPS);
    }

    // ── Static shot edges ─────────────────────────────────────────────────────

    @Test
    void targetDirectlyOverThePivotGivesFiniteOutputAndWarns() {
        ShooterOutput out = calc().calculateStaticShot("Hub", 0, 0, 0, 0, 0);
        assertTrue(Double.isFinite(out.rpm) && Double.isFinite(out.hoodAngle)
                && Double.isFinite(out.turretAngleRobotDeg), "output must be finite: " + out);
        assertTrue(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void extrapolatesBelowTheShortestRowAndWarns() {
        // 2 ft: the 62° group extrapolates 2 ft below its 4 ft row (score 4); 58° is 6 ft below 8.
        ShooterOutput out = shotFrom(2.0);
        assertEquals(62.0, out.hoodAngle, EPS);
        assertEquals(2250, out.rpm, EPS);            // 4→8 ft slope (125 rpm/ft) extended down
        assertTrue(out.warnings.contains(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE));
    }

    @Test
    void staticShotReportsDistanceAndFlightTime() {
        ShooterCalculator c = otmCalc(50, 5);
        assertEquals(5.0, c.calculateStaticShot("Hub", 0, 0, 3, 4, 0).distanceFt, EPS);   // 3-4-5
        ShooterOutput mid = c.calculateStaticShot("Hub", 0, 0, 15, 0, 180);
        assertEquals(15.0, mid.distanceFt, EPS);
        assertEquals(0.75, mid.timeOfFlightSecs, EPS);                     // 0.05 s/ft
    }

    @Test
    void outputToStringNamesModeAndWarnings() {
        String clean = shotFrom(12.0).toString();
        assertTrue(clean.contains("STATIC_SHOT") && clean.contains("none"), clean);
        assertTrue(shotFrom(20.0).toString().contains("DISTANCE_OUT_OF_TABLE_RANGE"));
    }

    @Test
    void calculatorWritesNothingToTheConsole() {
        // It runs every 20 ms while aiming; console output on the roboRIO is slow enough to
        // cause loop overruns (Q5). Values are logged through Dashboard by ShooterAimController.
        java.io.PrintStream original = System.out;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setOut(new java.io.PrintStream(captured));
        try {
            calc().calculateStaticShot("Hub", 0, 0, 12, 0, 180);
            calc().calculateStaticShot("Hub", 0, 0, 40, 0, 180);      // out of range, warns
            otmCalc(50, 5).calculateOnTheMove("Hub", 0, 0, 15, 0, 180, 3, 4, 30);
        } finally {
            System.setOut(original);
        }
        assertEquals("", captured.toString());
    }

    // ── Constructors ──────────────────────────────────────────────────────────

    private static MechanismConfig turret(double softMinDeg, double softMaxDeg) {
        return new MechanismConfig.Builder("Turret", new int[] { 30 }, MotorVendor.CTRE_TALONFX)
            .withSoftLimits(softMinDeg, softMaxDeg)
            .build();
    }

    @Test
    void turretConfigConstructorUsesItsSoftLimits() {
        ShooterCalculator fromConfig = new ShooterCalculator(PROFILE, 50, 3, turret(-120, 150));
        ShooterCalculator full       = new ShooterCalculator(PROFILE, 50, 3, -120, 150, -120, 150);
        assertEquals(-120.0, fromConfig.getTurretSoftLimitMinDeg(), EPS);
        assertEquals(150.0, fromConfig.getTurretSoftLimitMaxDeg(), EPS);

        ShooterOutput a = fromConfig.calculateStaticShot("Hub", 0, 0, 12, 0, 90);
        ShooterOutput b = full.calculateStaticShot("Hub", 0, 0, 12, 0, 90);
        assertAngleDegEquals(b.headingBoundsDeg[0], a.headingBoundsDeg[0], EPS);
        assertAngleDegEquals(b.headingBoundsDeg[1], a.headingBoundsDeg[1], EPS);
        assertEquals(b.warnings, a.warnings);
    }

    @Test
    void turretWithoutSoftLimitsNeverGivesNaNHeadingBounds() {
        // A continuous (slip-ring) turret has no soft limits. Heading bounds feed the drive
        // heading controller, so NaN here would reach SwerveDrive. Fails today (B5).
        ShooterCalculator c = new ShooterCalculator(PROFILE, 50, 3, turret(Double.NaN, Double.NaN));
        ShooterOutput out = c.calculateStaticShot("Hub", 0, 0, 12, 0, 90);
        assertTrue(Double.isFinite(out.headingBoundsDeg[0]) && Double.isFinite(out.headingBoundsDeg[1]),
            "heading bounds must be finite, were " + out.headingBoundsDeg[0] + ", " + out.headingBoundsDeg[1]);
        for (double hdg = -179; hdg <= 180; hdg += 1) {
            assertTrue(out.isHeadingInBounds(hdg), "heading " + hdg + "° should be allowed");
        }
        assertFalse(out.warnings.contains(ShooterWarning.TURRET_ANGLE_EXCEEDS_LIMITS));
    }

    @Test
    void turretThatCanFaceEveryDirectionAllowsEveryHeading() {
        // Soft range of 400°: aim − softMax and aim − softMin wrap past each other, which used
        // to give a 40° window instead of the whole circle (B5).
        ShooterCalculator c = new ShooterCalculator(PROFILE, 50, 3, -200, 200, -200, 200);
        ShooterOutput out = c.calculateStaticShot("Hub", 0, 0, 12, 0, 90);
        for (double hdg = -179; hdg <= 180; hdg += 1) {
            assertTrue(out.isHeadingInBounds(hdg), "heading " + hdg + "° should be allowed");
        }
    }

    @Test
    void pivotOffsetUsesTheWpilibRobotFrame() {
        // +X = forward, +Y = left (B7). Robot at the origin facing field +Y; target 10 ft
        // ahead of it. 12 in forward puts the pivot 1 ft closer; 12 in left puts it at
        // field (-1, 0).
        ShooterCalculator forward = new ShooterCalculator(
            new ShotProfile(OTM_PROFILE.table, 12.0, 0.0, 10.0), 50, 5, -180, 180, -180, 180);
        assertEquals(9.0, forward.calculateStaticShot("Hub", 0, 10, 0, 0, 90).distanceFt, EPS);

        ShooterCalculator left = new ShooterCalculator(
            new ShotProfile(OTM_PROFILE.table, 0.0, 12.0, 10.0), 50, 5, -180, 180, -180, 180);
        assertEquals(Math.sqrt(101.0), left.calculateStaticShot("Hub", 0, 10, 0, 0, 90).distanceFt, EPS);
    }

    // ── On the move ───────────────────────────────────────────────────────────
    // Table with real flight times: ToF = 0.05 s/ft, rpm = 3000 + 100 rpm/ft past 10 ft.
    // Pivot at robot center. Target at the field origin; robot on the +X axis facing it.

    private static final ShotProfile OTM_PROFILE = new ShotProfile(new LookupEntry[] {
        new LookupEntry("Hub", 3000, 60.0, 10, 0, 0.5),
        new LookupEntry("Hub", 4000, 60.0, 20, 0, 1.0),
    }, 0.0, 0.0, 10.0);

    private static ShooterCalculator otmCalc(double hz, int iterations) {
        return new ShooterCalculator(OTM_PROFILE, hz, iterations, -180, 180, -180, 180);
    }

    /** Robot at (15, 0) ft facing the target (heading 180°), with the given motion. */
    private static ShooterOutput otm(ShooterCalculator c, double vx, double vy, double omegaDegS) {
        return c.calculateOnTheMove("Hub", 0, 0, 15, 0, 180, vx, vy, omegaDegS);
    }

    @Test
    void stationaryOnTheMoveMatchesTheStaticShot() {
        ShooterCalculator c = otmCalc(50, 5);
        ShooterOutput still  = otm(c, 0, 0, 0);
        ShooterOutput stat   = c.calculateStaticShot("Hub", 0, 0, 15, 0, 180);
        assertEquals(stat.rpm, still.rpm, EPS);
        assertEquals(stat.hoodAngle, still.hoodAngle, EPS);
        assertAngleDegEquals(stat.turretAngleRobotDeg, still.turretAngleRobotDeg, EPS);
        assertAngleDegEquals(stat.shooterHeadingFieldDeg, still.shooterHeadingFieldDeg, EPS);
        assertEquals(stat.distanceFt, still.distanceFt, EPS);
        assertEquals(stat.timeOfFlightSecs, still.timeOfFlightSecs, EPS);
        assertFalse(still.warnings.contains(ShooterWarning.FLIGHT_TIME_DID_NOT_CONVERGE));
    }

    @Test
    void unknownTargetOnTheMoveReturnsEmptyOutputWithWarning() {
        ShooterOutput out = otmCalc(50, 5).calculateOnTheMove("Nope", 0, 0, 15, 0, 180, 0, 0, 0);
        assertTrue(out.warnings.contains(ShooterWarning.UNKNOWN_TARGET_TYPE));
        assertEquals(0.0, out.rpm, EPS);
    }

    @Test
    void speedAboveTheWarningThresholdWarns() {
        ShooterCalculator c = otmCalc(50, 5);
        assertFalse(otm(c, 0, 10.0, 0).warnings.contains(ShooterWarning.ROBOT_SPEED_TOO_HIGH),
            "exactly at the threshold is allowed");
        assertTrue(otm(c, 6.0, 8.1, 0).warnings.contains(ShooterWarning.ROBOT_SPEED_TOO_HIGH),
            "speed is the magnitude of (vx, vy): |(6, 8.1)| > 10");
    }

    @Test
    void sidewaysVelocityAimsAtTheVirtualTarget() {
        // Driving +Y at 4 ft/s, the ball inherits that velocity, so aim at the target shifted
        // by −v·ToF. With ToF = 0.05·D the exact solution is D² = 225 / 0.96, D = 15.309 ft.
        // A tight convergence tolerance (1 ms) and enough iterations reach it.
        ShooterOutput out = otm(otmCalc(1000, 50), 0, 4.0, 0);
        double d   = Math.sqrt(225.0 / 0.96);
        double tof = 0.05 * d;
        assertEquals(3000 + 100 * (d - 10), out.rpm, 0.5);
        assertAngleDegEquals(Math.toDegrees(Math.atan2(-4.0 * tof, -15.0)), out.shooterHeadingFieldDeg, 0.01);
        assertFalse(out.warnings.contains(ShooterWarning.FLIGHT_TIME_DID_NOT_CONVERGE));
    }

    @Test
    void flightTimeThatDoesNotSettleIsFlagged() {
        // One iteration with a 1 ms tolerance: the first refinement moves ToF by ~15 ms.
        assertTrue(otm(otmCalc(1000, 1), 0, 4.0, 0)
            .warnings.contains(ShooterWarning.FLIGHT_TIME_DID_NOT_CONVERGE));
        // At 50 Hz (20 ms tolerance) the same shot settles.
        assertFalse(otm(otmCalc(50, 5), 0, 4.0, 0)
            .warnings.contains(ShooterWarning.FLIGHT_TIME_DID_NOT_CONVERGE));
    }

    // ── On the move: release-time physics (bug B5) ────────────────────────────
    // The ball's path depends only on the pivot's position and velocity when it leaves the
    // shooter. Motion after release (later turning, later acceleration) can't affect it.

    @Test
    void spinningAboutThePivotDoesNotChangeTheAim() {
        // Pivot at the center of rotation, so the ball leaves with zero velocity: the turret
        // should aim exactly as for a static shot. Fails today: it aims relative to the
        // heading the robot will have after the flight (≈ 67° off at 90°/s).
        ShooterCalculator c = otmCalc(50, 5);
        ShooterOutput spinning = otm(c, 0, 0, 90.0);
        ShooterOutput stat     = c.calculateStaticShot("Hub", 0, 0, 15, 0, 180);
        assertAngleDegEquals(stat.turretAngleRobotDeg, spinning.turretAngleRobotDeg, 0.01);
        assertEquals(stat.rpm, spinning.rpm, 0.01);
    }

    @Test
    void spinningGivesAnOffCenterPivotItsTangentialVelocity() {
        // Pivot 12 in off the robot center, robot spinning 90°/s CCW, center not moving. The
        // ball leaves with the pivot's velocity ω × r, so the aim leads the target like a
        // sideways drive would. The pivot's field position comes from a static shot (distance
        // and heading), so this doesn't assume a pivot offset convention.
        ShotProfile offset = new ShotProfile(OTM_PROFILE.table, 12.0, 0.0, 10.0);
        ShooterCalculator c = new ShooterCalculator(offset, 1e6, 200, -180, 180, -180, 180);

        ShooterOutput stat = c.calculateStaticShot("Hub", 0, 0, 15, 0, 180);
        double hdg    = Math.toRadians(stat.shooterHeadingFieldDeg);
        double pivotX = -stat.distanceFt * Math.cos(hdg);      // target at the origin
        double pivotY = -stat.distanceFt * Math.sin(hdg);

        double omega = Math.toRadians(90.0);
        double vx = -omega * (pivotY - 0.0);                    // ω × (pivot − center)
        double vy =  omega * (pivotX - 15.0);

        // Solve T = 0.05 s/ft · |target − v·T − pivot| directly
        double t = 0.0;
        for (int i = 0; i < 200; i++) {
            t = 0.05 * Math.hypot(-vx * t - pivotX, -vy * t - pivotY);
        }
        double aimX = -vx * t, aimY = -vy * t;
        double d    = Math.hypot(aimX - pivotX, aimY - pivotY);
        double expectedHeading = Math.toDegrees(Math.atan2(aimY - pivotY, aimX - pivotX));

        ShooterOutput out = c.calculateOnTheMove("Hub", 0, 0, 15, 0, 180, 0, 0, 90.0);
        assertAngleDegEquals(expectedHeading, out.shooterHeadingFieldDeg, 1e-3);
        assertAngleDegEquals(expectedHeading - 180.0, out.turretAngleRobotDeg, 1e-3);
        assertEquals(d, out.distanceFt, 1e-4);
        assertEquals(3000 + 100 * (d - 10), out.rpm, 0.01);

        // Guard: the case must actually move the aim, or the test proves nothing
        assertTrue(Math.abs(expectedHeading - stat.shooterHeadingFieldDeg) > 1.0,
            "expected a lead of more than 1°, got " + (expectedHeading - stat.shooterHeadingFieldDeg));
    }

    // Acceleration is no longer an input: the ball keeps only its release velocity, so later
    // acceleration can't affect the shot (B5).
}
