package frc.lib.mechanisms.shooter;

/**
 * Robot-specific shooter data handed to ShooterCalculator: the shot lookup
 * table, the shooter pivot location, and the on-the-move speed warning limit.
 * The robot defines one in its constants (e.g. ShooterConstants.PROFILE); the
 * calculator itself holds no robot data, so it can be reused and unit-tested
 * with any table.
 *
 * <h2>Lookup table</h2>
 *
 * <p>Columns: targetType | rpm | hoodAngle | distance (ft) | xExitVel (ft/s) | ToF (s)
 * Rows need not be sorted. Multiple hood-angle groups per target type are
 * supported (a group = all rows for one target type at one hood angle). ShooterCalculator
 * picks the group closest to measured data and interpolates RPM along it; it never mixes
 * hood angles. Two rows with the same target type, hood angle and distance are rejected.
 *
 * <h2>Pivot frame</h2>
 *
 * <p>Robot-local inches in the WPILib robot frame: +X = forward of robot center,
 * +Y = left of robot center (the same frame as the drivetrain and camera transforms).
 * All table distances are measured from this point.
 */
public final class ShotProfile {

    /** One row of the shot profile lookup table. */
    public static class LookupEntry {

        public final String targetType;
        public final double rpm;
        public final double hoodAngle;
        public final double distance;        // feet
        public final double xExitVelocity;   // ft/s — stored for future use
        public final double timeOfFlight;    // seconds (0.0 = placeholder)

        /**
         * @param targetType    String key — must match the targetType passed to
         *                      ShooterCalculator.calculate*() at the call site.
         * @param rpm           Flywheel shaft speed (RPM) at this distance.
         * @param hoodAngle     Hood angle (degrees) at this distance.
         * @param distance      Distance from shooter pivot to target (feet).
         * @param xExitVelocity Horizontal ball exit velocity (ft/s) — for future use.
         * @param timeOfFlight  Ball time-of-flight (seconds). Use 0.0 as a placeholder
         *                      until measured; OnTheMove accuracy requires real values.
         */
        public LookupEntry(
                String targetType,
                double rpm,
                double hoodAngle,
                double distance,
                double xExitVelocity,
                double timeOfFlight) {

            this.targetType    = targetType;
            this.rpm           = rpm;
            this.hoodAngle     = hoodAngle;
            this.distance      = distance;
            this.xExitVelocity = xExitVelocity;
            this.timeOfFlight  = timeOfFlight;
        }
    }

    /** Shot profile rows. */
    public final LookupEntry[] table;
    /** Shooter pivot X offset from robot center (inches, forward positive). */
    public final double pivotOffsetXIn;
    /** Shooter pivot Y offset from robot center (inches, left positive). */
    public final double pivotOffsetYIn;
    /** Robot speed (ft/s) above which ROBOT_SPEED_TOO_HIGH is flagged. */
    public final double robotSpeedWarningFtS;

    public ShotProfile(LookupEntry[] table,
                       double pivotOffsetXIn, double pivotOffsetYIn,
                       double robotSpeedWarningFtS) {
        if (table == null || table.length == 0)
            throw new IllegalArgumentException("ShotProfile: table must not be empty");
        rejectDuplicateRows(table);
        this.table                = table.clone();
        this.pivotOffsetXIn       = pivotOffsetXIn;
        this.pivotOffsetYIn       = pivotOffsetYIn;
        this.robotSpeedWarningFtS = robotSpeedWarningFtS;
    }

    /**
     * Two rows with the same target, hood angle and distance are ambiguous (which RPM is
     * right?) and make extrapolation divide by zero. The same distance under another hood
     * angle or target is fine.
     */
    private static void rejectDuplicateRows(LookupEntry[] table) {
        for (int i = 0; i < table.length; i++) {
            for (int j = i + 1; j < table.length; j++) {
                LookupEntry a = table[i], b = table[j];
                if (a.targetType.equals(b.targetType)
                        && Double.compare(a.hoodAngle, b.hoodAngle) == 0
                        && Double.compare(a.distance, b.distance) == 0) {
                    throw new IllegalArgumentException(String.format(
                        "ShotProfile: rows %d and %d are both '%s' at hood %.2f°, %.2f ft",
                        i, j, a.targetType, a.hoodAngle, a.distance));
                }
            }
        }
    }
}
