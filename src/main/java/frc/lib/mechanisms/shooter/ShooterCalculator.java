package frc.lib.mechanisms.shooter;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import frc.lib.mechanisms.shooter.ShotProfile.LookupEntry;
import frc.lib.control.MechanismConfig;

/**
 * Pure-math shooting calculator — no hardware, no WPILib dependencies.
 * Testable in isolation from a standard Java main().
 *
 * <p>Two entry points:
 *
 * <ul>
 *   <li>{@code calculateStaticShot()} — robot is fully stopped when firing</li>
 *   <li>{@code calculateOnTheMove()} — robot is moving; compensates for robot and turret motion during ball flight</li>
 * </ul>
 *
 * <p>Shot profiles (RPM, hood angle, ToF), pivot geometry and the speed warning
 * threshold come from the ShotProfile passed to the constructor; turret limits
 * are constructor parameters too. Nothing here reads robot constants, so tests
 * can supply any table (see ShooterCalculatorTest).
 *
 * <h2>Units at this interface</h2>
 *
 * <ul>
 *   <li><b>Angles</b>: degrees</li>
 *   <li><b>Linear distances</b>: feet</li>
 *   <li><b>Linear velocities</b>: ft/s</li>
 *   <li><b>Linear accels</b>: ft/s²</li>
 *   <li><b>Angular velocities</b>: deg/s</li>
 *   <li><b>Angular accelerations</b>: deg/s²</li>
 * </ul>
 *
 * <h2>Output</h2>
 *
 * <p>ShooterOutput contains:
 *
 * <ul>
 *   <li>{@code rpm, hoodAngle} — feed directly to ShooterMechanism</li>
 *   <li>{@code turretAngleRobotDeg} — commanded turret angle (robot-relative)</li>
 *   <li>{@code shooterHeadingFieldDeg} — absolute field heading from pivot to target</li>
 *   <li>{@code shooterHeadingRobotDeg} — same, robot-relative</li>
 *   <li>{@code headingBoundsDeg} — [min, max] absolute robot headings that keep the turret within its soft stops; used by; ShooterAimController to bound drive heading</li>
 *   <li>{@code warnings} — set of ShooterWarning flags</li>
 * </ul>
 */
public class ShooterCalculator {

    /**
     * How many feet of interpolation one foot of extrapolation counts as when choosing a hood
     * group. Extrapolating has no measured row on the far side to bound the error. Move this
     * into ShotProfile if tuning shows it needs to differ per robot.
     */
    private static final double EXTRAPOLATION_PENALTY = 2.0;

    /** Hood-group scores within this many feet are a tie (guards against rounding). */
    private static final double SCORE_TIE_TOLERANCE_FT = 1e-9;

    // =========================================================================
    // Constructor / instance configuration
    // =========================================================================

    private final ShotProfile profile;
    private final double controlLoopHz;
    private final int    maxFlightTimeIterations;
    private final double turretSoftLimitMinDeg;
    private final double turretSoftLimitMaxDeg;
    private final double turretHardLimitMinDeg;
    private final double turretHardLimitMaxDeg;

    /**
     * Convenience constructor — reads turret soft limits directly from the turret's
     * MechanismConfig so the values stay in one place.
     *
     * <p>MechanismConfig.softLimitReverseDeg → soft min (most-negative allowed angle)
     * MechanismConfig.softLimitForwardDeg → soft max (most-positive allowed angle)
     *
     * <p>Hard limits are set equal to the soft limits since MechanismConfig has no
     * separate hard-stop field — motor-controller hard limits are enforced in hardware,
     * not here. The TURRET_ANGLE_EXCEEDS_LIMITS warning will therefore fire at the
     * same threshold as the soft limits.
     *
     * <p>For SWERVE_AS_TURRET (no physical turret), use the full constructor and pass
     * softMin = softMax = hardMin = hardMax = 0.0. The heading bounds will collapse
     * to a tight window around the exact aim heading.
     *
     * @param profile                 Shot table, pivot geometry, speed warning threshold.
     * @param controlLoopHz           Control loop rate (Hz).
     * @param maxFlightTimeIterations Maximum ToF refinement iterations for OnTheMove.
     * @param turretConfig            MechanismConfig of the turret sub-mechanism.
     */
    public ShooterCalculator(
            ShotProfile profile,
            double controlLoopHz,
            int    maxFlightTimeIterations,
            MechanismConfig turretConfig) {
        this(profile, controlLoopHz, maxFlightTimeIterations,
             turretConfig.softLimitReverseDeg,
             turretConfig.softLimitForwardDeg,
             turretConfig.softLimitReverseDeg,
             turretConfig.softLimitForwardDeg);
    }

    /**
     * Full constructor — use when turret limits are not backed by a MechanismConfig
     * (e.g. SWERVE_AS_TURRET, or unit tests).
     *
     * @param profile                  Shot table, pivot geometry, speed warning threshold.
     * @param controlLoopHz            Control loop rate (Hz) — used as convergence
     *                                 tolerance for ToF iteration (1 loop period).
     * @param maxFlightTimeIterations  Maximum ToF refinement iterations for OnTheMove.
     * @param turretSoftLimitMinDeg    Software minimum turret angle (robot-relative °).
     * @param turretSoftLimitMaxDeg    Software maximum turret angle (robot-relative °).
     * @param turretHardLimitMinDeg    Physical hard-stop minimum (robot-relative °).
     * @param turretHardLimitMaxDeg    Physical hard-stop maximum (robot-relative °).
     */
    public ShooterCalculator(
            ShotProfile profile,
            double controlLoopHz,
            int    maxFlightTimeIterations,
            double turretSoftLimitMinDeg,
            double turretSoftLimitMaxDeg,
            double turretHardLimitMinDeg,
            double turretHardLimitMaxDeg) {

        this.profile                 = profile;
        this.controlLoopHz           = controlLoopHz;
        this.maxFlightTimeIterations = maxFlightTimeIterations;
        this.turretSoftLimitMinDeg   = turretSoftLimitMinDeg;
        this.turretSoftLimitMaxDeg   = turretSoftLimitMaxDeg;
        this.turretHardLimitMinDeg   = turretHardLimitMinDeg;
        this.turretHardLimitMaxDeg   = turretHardLimitMaxDeg;
    }

    // =========================================================================
    // Shot Mode
    // =========================================================================

    public enum ShotMode {
        /** Robot is fully stopped before firing. */
        STATIC_SHOT,
        /** Robot is moving while firing; uses motion compensation. */
        ON_THE_MOVE
    }

    // =========================================================================
    // Warning Flags
    // =========================================================================

    public enum ShooterWarning {
        /** Calculated distance is outside the lookup table range; result is extrapolated. */
        DISTANCE_OUT_OF_TABLE_RANGE,
        /** ToF iterations did not converge to a stable solution. */
        FLIGHT_TIME_DID_NOT_CONVERGE,
        /** Commanded turret angle exceeds one or more mechanical limits. */
        TURRET_ANGLE_EXCEEDS_LIMITS,
        /** Robot speed is high enough that motion compensation reliability is reduced. */
        ROBOT_SPEED_TOO_HIGH,
        /** No lookup entries found for the requested target type. */
        UNKNOWN_TARGET_TYPE
    }

    // =========================================================================
    // Shooter Output
    // =========================================================================

    public static class ShooterOutput {

        /** Hood angle (degrees). Feed to ShooterMechanism.setHoodDeg(). */
        public final double hoodAngle;

        /** Flywheel speed (RPM). Feed to ShooterMechanism.setFlywheelRpm(). */
        public final double rpm;

        /**
         * Distance the shot was looked up at (feet): pivot to target for a static shot,
         * pivot to the motion-compensated aim point on the move.
         */
        public final double distanceFt;

        /** Ball time of flight used (seconds), from the table's ToF column. */
        public final double timeOfFlightSecs;

        /** Which calculation path produced this output. */
        public final ShotMode shotMode;

        /** Any degraded-accuracy or range flags raised during calculation. */
        public final Set<ShooterWarning> warnings;

        /**
         * Absolute field-frame angle from shooter pivot to target (degrees).
         * 0° = field +X axis, CCW positive, range (-180°, 180°].
         */
        public final double shooterHeadingFieldDeg;

        /**
         * Angle from shooter pivot to target relative to robot heading (degrees).
         * 0° = robot forward, positive = left of robot, range (-180°, 180°].
         * For a non-turret robot this is the rotation the whole robot must execute.
         */
        public final double shooterHeadingRobotDeg;

        /**
         * Commanded turret angle relative to the robot body (degrees).
         * 0° = turret aligned with robot forward.
         * For OnTheMove this accounts for where the turret will have drifted by
         * the time the ball arrives. For StaticShot equals shooterHeadingRobotDeg.
         */
        public final double turretAngleRobotDeg;

        /**
         * Commanded turret angle in the field frame (degrees).
         * 0° = field +X axis, CCW positive.
         */
        public final double turretAngleFieldDeg;

        /**
         * Absolute robot heading bounds [min, max] (degrees, field frame) within
         * which the turret can reach the target without exceeding its soft stops.
         *
         * <p>Derivation: turretAngle_robot = aimFieldDeg − robotHeadingDeg.
         * Rearranging for robotHeadingDeg within [softMin, softMax]:
         *
         * <pre>{@code
         * bounds[0] = normalize(aimFieldDeg − softLimitMax)  ← min robot heading
         * bounds[1] = normalize(aimFieldDeg − softLimitMin)  ← max robot heading
         * }</pre>
         *
         * <p>Pass these to TeleopDrive.enableHeadingBound() so the driver
         * retains translation freedom while heading stays within the valid window.
         *
         * <p>For swerve-as-turret (softMin == softMax == 0°) the bounds collapse to
         * [aimFieldDeg, aimFieldDeg] — robot must face the target exactly.
         */
        public final double[] headingBoundsDeg;   // [min, max]

        public ShooterOutput(
                double hoodAngle,
                double rpm,
                double distanceFt,
                double timeOfFlightSecs,
                ShotMode shotMode,
                double shooterHeadingFieldDeg,
                double shooterHeadingRobotDeg,
                double turretAngleRobotDeg,
                double turretAngleFieldDeg,
                double[] headingBoundsDeg,
                Set<ShooterWarning> warnings) {

            this.hoodAngle              = hoodAngle;
            this.rpm                    = rpm;
            this.distanceFt             = distanceFt;
            this.timeOfFlightSecs       = timeOfFlightSecs;
            this.shotMode               = shotMode;
            this.shooterHeadingFieldDeg = shooterHeadingFieldDeg;
            this.shooterHeadingRobotDeg = shooterHeadingRobotDeg;
            this.turretAngleRobotDeg    = turretAngleRobotDeg;
            this.turretAngleFieldDeg    = turretAngleFieldDeg;
            this.headingBoundsDeg       = headingBoundsDeg;
            this.warnings               = warnings;
        }

        public boolean hasWarnings() {
            return !warnings.isEmpty();
        }

        /**
         * True when the robot heading is within headingBoundsDeg.
         *
         * <p>Uses a wrap-aware arc check so results are correct when the valid window
         * crosses the ±180° boundary (e.g., bounds = [150°, -160°]).
         *
         * <p>Arc convention: the valid window is the CW arc from bounds[0] to bounds[1].
         * If bounds[0] ≤ bounds[1] the arc does not wrap; otherwise it crosses ±180°.
         */
        public boolean isHeadingInBounds(double robotHeadingDeg) {
            return isInArc(robotHeadingDeg, headingBoundsDeg[0], headingBoundsDeg[1]);
        }

        /**
         * Static helper — wrap-aware arc membership test.
         * Returns true when {@code angle} lies in the CW arc from {@code arcMin} to {@code arcMax}.
         */
        public static boolean isInArc(double angle, double arcMin, double arcMax) {
            if (arcMin <= arcMax) {
                return angle >= arcMin && angle <= arcMax;
            } else {
                // Arc wraps through ±180°
                return angle >= arcMin || angle <= arcMax;
            }
        }

        @Override
        public String toString() {
            return String.format(
                "[%s]  Hood: %.2f°  RPM: %.1f  " +
                "Heading(field): %.2f°  Heading(robot): %.2f°  " +
                "Turret(robot): %.2f°  Turret(field): %.2f°  " +
                "HeadingBounds: [%.2f°, %.2f°]  " +
                "Warnings: %s",
                shotMode, hoodAngle, rpm,
                shooterHeadingFieldDeg, shooterHeadingRobotDeg,
                turretAngleRobotDeg, turretAngleFieldDeg,
                headingBoundsDeg[0], headingBoundsDeg[1],
                warnings.isEmpty() ? "none" : warnings.toString());
        }
    }

    // =========================================================================
    // Soft limit accessors
    // Used by ShooterAimController to command the turret to its wait positions
    // when the target heading falls outside the reachable window.
    // =========================================================================

    /** Turret soft limit minimum (robot-relative degrees, most-negative allowed angle). */
    public double getTurretSoftLimitMinDeg() { return turretSoftLimitMinDeg; }

    /** Turret soft limit maximum (robot-relative degrees, most-positive allowed angle). */
    public double getTurretSoftLimitMaxDeg() { return turretSoftLimitMaxDeg; }

    // =========================================================================
    // Primary entry point — StaticShot
    //
    // @param targetType       Must match a targetType key in profile.table
    // @param targetX          Field X of target (feet)
    // @param targetY          Field Y of target (feet)
    // @param robotX           Field X of robot center (feet)
    // @param robotY           Field Y of robot center (feet)
    // @param robotHeadingDeg  Robot heading (degrees, 0° = field +X, CCW positive)
    // =========================================================================
    public ShooterOutput calculateStaticShot(
            String targetType,
            double targetX,    double targetY,
            double robotX,     double robotY,
            double robotHeadingDeg) {

        Set<ShooterWarning> warnings = EnumSet.noneOf(ShooterWarning.class);

        if (!targetTypeExists(targetType)) {
            warnings.add(ShooterWarning.UNKNOWN_TARGET_TYPE);
            return emptyOutput(ShotMode.STATIC_SHOT, warnings);
        }

        // --- 1. Project pivot to field frame ---
        double[] pivotField = pivotToFieldFrame(robotX, robotY, robotHeadingDeg);
        double pivotFieldX  = pivotField[0];
        double pivotFieldY  = pivotField[1];

        // --- 2. Distance and headings from pivot to target ---
        double dx                    = targetX - pivotFieldX;
        double dy                    = targetY - pivotFieldY;
        double distanceFt            = Math.sqrt(dx * dx + dy * dy);
        double headingFieldDeg       = Math.toDegrees(Math.atan2(dy, dx));
        double headingRobotDeg       = normalizeAngleDeg(headingFieldDeg - robotHeadingDeg);

        System.out.printf("[StaticShot] Pivot field pos      : (%.3f, %.3f)%n", pivotFieldX, pivotFieldY);
        System.out.printf("[StaticShot] Distance to target   : %.3f ft%n",      distanceFt);
        System.out.printf("[StaticShot] Heading (field)      : %.2f°%n",         headingFieldDeg);
        System.out.printf("[StaticShot] Heading (robot)      : %.2f°%n",         headingRobotDeg);

        // --- 3. Lookup and interpolate ---
        InterpolationResult result = interpolate(targetType, distanceFt, warnings);

        // For StaticShot turret angle equals the shooter heading (robot aims at target)
        double turretAngleRobotDeg = headingRobotDeg;
        double turretAngleFieldDeg = headingFieldDeg;

        checkTurretLimits(turretAngleRobotDeg, warnings);

        // --- 4. Robot heading bounds ---
        // Range of robot headings within which the turret stays inside soft stops.
        double[] headingBoundsDeg = computeHeadingBounds(headingFieldDeg);

        return new ShooterOutput(
                result.hoodAngle, result.rpm,
                distanceFt, result.timeOfFlight,
                ShotMode.STATIC_SHOT,
                headingFieldDeg, headingRobotDeg,
                turretAngleRobotDeg, turretAngleFieldDeg,
                headingBoundsDeg,
                warnings);
    }

    // =========================================================================
    // Primary entry point — OnTheMove
    //
    // All angles in degrees, distances in feet, velocities in ft/s,
    // accelerations in ft/s², angular velocities in deg/s,
    // angular accelerations in deg/s².
    //
    // @param targetType            Must match a targetType key in LOOKUP_TABLE
    // @param targetX               Field X of target (feet)
    // @param targetY               Field Y of target (feet)
    // @param robotX                Field X of robot center (feet)
    // @param robotY                Field Y of robot center (feet)
    // @param robotHeadingDeg       Robot heading (0° = field +X)
    // @param robotLinVelX          Robot linear velocity — field X component (ft/s)
    // @param robotLinVelY          Robot linear velocity — field Y component (ft/s)
    // @param robotLinAccelX        Robot linear acceleration — field X component (ft/s²)
    // @param robotLinAccelY        Robot linear acceleration — field Y component (ft/s²)
    // @param robotAngVelDegS       Robot angular velocity (deg/s, CCW positive)
    // @param robotAngAccelDegS2    Robot angular acceleration (deg/s², CCW positive)
    // @param corX                  Center of rotation — robot-relative X (feet, 0 = robot center)
    // @param corY                  Center of rotation — robot-relative Y (feet, 0 = robot center)
    // @param turretAngleRobotDeg   Current turret angle relative to robot body (0°=fwd)
    // @param turretAngVelDegS      Turret angular velocity (deg/s, CCW positive, robot-relative)
    // @param turretAngAccelDegS2   Turret angular acceleration (deg/s², CCW positive, robot-relative)
    // =========================================================================
    public ShooterOutput calculateOnTheMove(
            String targetType,
            double targetX,           double targetY,
            double robotX,            double robotY,
            double robotHeadingDeg,
            double robotLinVelX,      double robotLinVelY,
            double robotLinAccelX,    double robotLinAccelY,
            double robotAngVelDegS,   double robotAngAccelDegS2,
            double corX,              double corY,
            double turretAngleRobotDeg,
            double turretAngVelDegS,  double turretAngAccelDegS2) {

        Set<ShooterWarning> warnings = EnumSet.noneOf(ShooterWarning.class);

        if (!targetTypeExists(targetType)) {
            warnings.add(ShooterWarning.UNKNOWN_TARGET_TYPE);
            return emptyOutput(ShotMode.ON_THE_MOVE, warnings);
        }

        // Flag if robot speed is high enough to reduce compensation reliability
        double robotSpeed = Math.sqrt(robotLinVelX * robotLinVelX + robotLinVelY * robotLinVelY);
        if (robotSpeed > profile.robotSpeedWarningFtS) {
            warnings.add(ShooterWarning.ROBOT_SPEED_TOO_HIGH);
        }

        // --- 1. Current pivot field position ---
        double[] pivotField  = pivotToFieldFrame(robotX, robotY, robotHeadingDeg);
        double pivotFieldX   = pivotField[0];
        double pivotFieldY   = pivotField[1];

        // --- 2. Initial distance estimate using current pivot position ---
        double dxNow         = targetX - pivotFieldX;
        double dyNow         = targetY - pivotFieldY;
        double distanceNow   = Math.sqrt(dxNow * dxNow + dyNow * dyNow);

        // --- 3. Iterative ToF refinement ---
        // Seed with ToF from the table at the current distance, then refine
        // by projecting the pivot position forward by dt and recomputing distance.
        double estimatedToF      = lookupToF(targetType, distanceNow);
        double compensatedDistFt = distanceNow;
        double projPivotX        = pivotFieldX;
        double projPivotY        = pivotFieldY;
        double projRobotHeadDeg  = robotHeadingDeg;
        boolean converged        = false;

        for (int i = 0; i < maxFlightTimeIterations; i++) {
            double dt = estimatedToF;

            // Project robot heading at t+dt (constant-acceleration rotational kinematics)
            projRobotHeadDeg = normalizeAngleDeg(
                    robotHeadingDeg
                    + robotAngVelDegS    * dt
                    + 0.5 * robotAngAccelDegS2 * dt * dt);

            // Project robot center position at t+dt using both linear and
            // rotational motion about the provided center of rotation.
            //
            // Step A: linear displacement from robot center
            double linearDispX = robotLinVelX * dt + 0.5 * robotLinAccelX * dt * dt;
            double linearDispY = robotLinVelY * dt + 0.5 * robotLinAccelY * dt * dt;

            // Step B: rotational displacement of robot center about the CoR.
            // corX/corY are robot-relative — convert to field frame first.
            double corHeadingRad = Math.toRadians(robotHeadingDeg);
            double corFieldX     = robotX + corX * Math.cos(corHeadingRad)
                                          - corY * Math.sin(corHeadingRad);
            double corFieldY     = robotY + corX * Math.sin(corHeadingRad)
                                          + corY * Math.cos(corHeadingRad);

            double robotAngDispDeg = robotAngVelDegS * dt
                                   + 0.5 * robotAngAccelDegS2 * dt * dt;
            double robotAngDispRad = Math.toRadians(robotAngDispDeg);

            // Rotate robot center about the field-frame CoR
            double rX = robotX - corFieldX;
            double rY = robotY - corFieldY;
            double projRobotX = corFieldX
                    + rX * Math.cos(robotAngDispRad) - rY * Math.sin(robotAngDispRad)
                    + linearDispX;
            double projRobotY = corFieldY
                    + rX * Math.sin(robotAngDispRad) + rY * Math.cos(robotAngDispRad)
                    + linearDispY;

            // Project pivot to field frame using projected robot pose
            double[] projPivot = pivotToFieldFrame(projRobotX, projRobotY, projRobotHeadDeg);
            projPivotX = projPivot[0];
            projPivotY = projPivot[1];

            // Compensated distance from projected pivot to target
            double dxComp = targetX - projPivotX;
            double dyComp = targetY - projPivotY;
            compensatedDistFt = Math.sqrt(dxComp * dxComp + dyComp * dyComp);

            // Look up refined ToF at compensated distance
            double newToF = lookupToF(targetType, compensatedDistFt);

            // Converged if ToF changed by less than one control loop period
            if (Math.abs(newToF - estimatedToF) < (1.0 / controlLoopHz)) {
                estimatedToF = newToF;
                converged    = true;
                break;
            }

            estimatedToF = newToF;
        }

        if (!converged) {
            warnings.add(ShooterWarning.FLIGHT_TIME_DID_NOT_CONVERGE);
        }

        // --- 4. Project turret aim direction at t+dt ---
        double turretAngDispDeg   = turretAngVelDegS    * estimatedToF
                                  + 0.5 * turretAngAccelDegS2 * estimatedToF * estimatedToF;
        double projTurretRobotDeg = normalizeAngleDeg(turretAngleRobotDeg + turretAngDispDeg);
        // projTurretFieldDeg is not used downstream but kept for potential telemetry
        @SuppressWarnings("unused")
        double projTurretFieldDeg = normalizeAngleDeg(projRobotHeadDeg + projTurretRobotDeg);

        // --- 5. Required aim heading at t+dt ---
        double dxComp              = targetX - projPivotX;
        double dyComp              = targetY - projPivotY;
        double aimHeadingFieldDeg  = Math.toDegrees(Math.atan2(dyComp, dxComp));
        double aimHeadingRobotDeg  = normalizeAngleDeg(aimHeadingFieldDeg - projRobotHeadDeg);

        // --- 6. Commanded turret angle ---
        double cmdTurretRobotDeg = normalizeAngleDeg(aimHeadingRobotDeg);
        double cmdTurretFieldDeg = normalizeAngleDeg(projRobotHeadDeg + cmdTurretRobotDeg);

        checkTurretLimits(cmdTurretRobotDeg, warnings);

        // --- 7. Lookup and interpolate RPM and hood angle ---
        InterpolationResult result = interpolate(targetType, compensatedDistFt, warnings);

        System.out.printf("[OnTheMove] Current pivot pos         : (%.3f, %.3f)%n", pivotFieldX,   pivotFieldY);
        System.out.printf("[OnTheMove] Projected pivot pos       : (%.3f, %.3f)%n", projPivotX,    projPivotY);
        System.out.printf("[OnTheMove] Compensated distance      : %.3f ft%n",      compensatedDistFt);
        System.out.printf("[OnTheMove] Estimated ToF             : %.4f s%n",        estimatedToF);
        System.out.printf("[OnTheMove] Converged                 : %b%n",            converged);
        System.out.printf("[OnTheMove] Aim heading (field)       : %.2f°%n",         aimHeadingFieldDeg);
        System.out.printf("[OnTheMove] Aim heading (robot)       : %.2f°%n",         aimHeadingRobotDeg);
        System.out.printf("[OnTheMove] Cmd turret angle (robot)  : %.2f°%n",         cmdTurretRobotDeg);
        System.out.printf("[OnTheMove] Cmd turret angle (field)  : %.2f°%n",         cmdTurretFieldDeg);

        // --- 8. Robot heading bounds ---
        double[] headingBoundsDeg = computeHeadingBounds(aimHeadingFieldDeg);

        return new ShooterOutput(
                result.hoodAngle, result.rpm,
                compensatedDistFt, estimatedToF,
                ShotMode.ON_THE_MOVE,
                aimHeadingFieldDeg, aimHeadingRobotDeg,
                cmdTurretRobotDeg, cmdTurretFieldDeg,
                headingBoundsDeg,
                warnings);
    }

    // =========================================================================
    // Interpolation
    //
    // Filters by targetType, then by hood angle groups, interpolates RPM and
    // ToF on distance, selects the hood angle group closest to measured data:
    // distance to its nearest row, × EXTRAPOLATION_PENALTY when it must
    // extrapolate. DISTANCE_OUT_OF_TABLE_RANGE only when no group brackets
    // the distance.
    //
    // Exact-distance hits: use that entry's values directly. If multiple hood
    // angles share the exact distance, the lower hood angle is preferred.
    //
    // Out-of-range distance: extrapolate using the two nearest entries on the
    // closest side rather than snapping to a single edge value.
    // =========================================================================

    private static class InterpolationResult {
        final double hoodAngle;
        final double rpm;
        final double timeOfFlight;

        InterpolationResult(double hoodAngle, double rpm, double timeOfFlight) {
            this.hoodAngle    = hoodAngle;
            this.rpm          = rpm;
            this.timeOfFlight = timeOfFlight;
        }
    }

    private InterpolationResult interpolate(
            String targetType,
            double distanceFt,
            Set<ShooterWarning> warnings) {

        double[] uniqueAngles = getUniqueHoodAngles(targetType);

        // --- Exact-distance match: use the entry with the lowest hood angle ---
        LookupEntry exactMatch = null;
        for (LookupEntry e : profile.table) {
            if (!e.targetType.equals(targetType)) continue;
            if (e.distance == distanceFt) {
                if (exactMatch == null || e.hoodAngle < exactMatch.hoodAngle) {
                    exactMatch = e;
                }
            }
        }
        if (exactMatch != null) {
            return new InterpolationResult(
                    exactMatch.hoodAngle,
                    exactMatch.rpm,
                    exactMatch.timeOfFlight);
        }

        // --- Choose a hood group, then interpolate (or extrapolate) along it ---
        // Each group is scored by how far the distance is from its nearest measured row, since
        // accuracy depends on closeness to real data. Extrapolating has no second row on the far
        // side to bound it, so its distance counts EXTRAPOLATION_PENALTY times. Lowest score
        // wins; ties go to an interpolating group, then to the lowest hood angle.
        double  bestAngle        = Double.NaN;
        double  bestRPM          = Double.NaN;
        double  bestToF          = Double.NaN;
        double  bestScore        = Double.POSITIVE_INFINITY;
        boolean bestExtrapolates = true;
        boolean anyGroupBrackets = false;

        for (double angle : uniqueAngles) {
            LookupEntry[] group = getEntriesForAngle(targetType, angle);   // sorted by distance
            if (group.length < 2) continue;

            LookupEntry lower = null;
            LookupEntry upper = null;

            for (LookupEntry e : group) {
                if (e.distance <= distanceFt) {
                    if (lower == null || e.distance > lower.distance) lower = e;
                }
                if (e.distance >= distanceFt) {
                    if (upper == null || e.distance < upper.distance) upper = e;
                }
            }

            boolean extrapolates;
            double  score;
            if (lower == null) {               // shorter than the group's shortest row
                lower = group[0];
                upper = group[1];
                extrapolates = true;
                score = (lower.distance - distanceFt) * EXTRAPOLATION_PENALTY;
            } else if (upper == null) {        // longer than the group's longest row
                lower = group[group.length - 2];
                upper = group[group.length - 1];
                extrapolates = true;
                score = (distanceFt - upper.distance) * EXTRAPOLATION_PENALTY;
            } else {                           // bracketed (exact matches returned above)
                extrapolates = false;
                score = Math.min(distanceFt - lower.distance, upper.distance - distanceFt);
                anyGroupBrackets = true;
            }

            if (!isBetterGroup(score, extrapolates, angle, bestScore, bestExtrapolates, bestAngle)) {
                continue;
            }

            double t = (distanceFt - lower.distance) / (upper.distance - lower.distance);
            bestAngle        = angle;
            bestRPM          = lower.rpm          + t * (upper.rpm          - lower.rpm);
            bestToF          = lower.timeOfFlight + t * (upper.timeOfFlight - lower.timeOfFlight);
            bestScore        = score;
            bestExtrapolates = extrapolates;
        }

        // No hood group has two rows to interpolate between (e.g. a one-row table early in
        // the season): hold the nearest row's values rather than return NaN.
        if (Double.isNaN(bestAngle)) {
            LookupEntry nearest = nearestEntry(targetType, distanceFt);
            warnings.add(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE);
            return new InterpolationResult(nearest.hoodAngle, nearest.rpm, nearest.timeOfFlight);
        }

        // Out of range only when no group covers the distance. A short extrapolation chosen
        // over a wide bracket is still inside the table.
        if (!anyGroupBrackets) {
            warnings.add(ShooterWarning.DISTANCE_OUT_OF_TABLE_RANGE);
        }

        return new InterpolationResult(bestAngle, bestRPM, bestToF);
    }

    // =========================================================================
    // ToF lookup helper for OnTheMove seeding
    // =========================================================================
    private double lookupToF(String targetType, double distanceFt) {
        Set<ShooterWarning> dummy = EnumSet.noneOf(ShooterWarning.class);
        return interpolate(targetType, distanceFt, dummy).timeOfFlight;
    }

    // =========================================================================
    // Heading bounds helper
    //
    // Returns [minRobotHeading, maxRobotHeading] in degrees (field frame) such
    // that the turret stays within its soft stops while aimed at the target.
    //
    //   turretAngle_robot = aimFieldDeg - robotHeadingDeg
    //   Solving for robotHeadingDeg within [softMin, softMax]:
    //     robotHeadingDeg ∈ [aimFieldDeg - softMax, aimFieldDeg - softMin]
    //
    // A turret that can face every direction (a soft limit disabled with NaN, or a soft range
    // of 360° or more) allows every robot heading: [-180°, 180°].
    // =========================================================================
    private double[] computeHeadingBounds(double aimHeadingFieldDeg) {
        if (turretCanFaceEveryDirection()) {
            return new double[] { -180.0, 180.0 };
        }
        return new double[] {
            normalizeAngleDeg(aimHeadingFieldDeg - turretSoftLimitMaxDeg),
            normalizeAngleDeg(aimHeadingFieldDeg - turretSoftLimitMinDeg)
        };
    }

    /** True when the turret's soft limits don't restrict its direction at all. */
    private boolean turretCanFaceEveryDirection() {
        return Double.isNaN(turretSoftLimitMinDeg) || Double.isNaN(turretSoftLimitMaxDeg)
            || turretSoftLimitMaxDeg - turretSoftLimitMinDeg >= 360.0;
    }

    // =========================================================================
    // Lookup table helpers
    // =========================================================================

    private boolean targetTypeExists(String targetType) {
        for (LookupEntry e : profile.table) {
            if (e.targetType.equals(targetType)) return true;
        }
        return false;
    }

    /**
     * Whether a hood group beats the best so far: lower score; on a tie, an interpolating group
     * over an extrapolating one, then the lower hood angle (so table order never decides).
     */
    private static boolean isBetterGroup(double score, boolean extrapolates, double hoodAngle,
                                         double bestScore, boolean bestExtrapolates,
                                         double bestHoodAngle) {
        if (score < bestScore - SCORE_TIE_TOLERANCE_FT) return true;
        if (score > bestScore + SCORE_TIE_TOLERANCE_FT) return false;
        if (extrapolates != bestExtrapolates)            return !extrapolates;
        return hoodAngle < bestHoodAngle;
    }

    /** Row of {@code targetType} closest in distance; ties go to the lowest hood angle. */
    private LookupEntry nearestEntry(String targetType, double distanceFt) {
        LookupEntry best = null;
        for (LookupEntry e : profile.table) {
            if (!e.targetType.equals(targetType)) continue;
            if (best == null) { best = e; continue; }
            double d = Math.abs(e.distance - distanceFt);
            double bestD = Math.abs(best.distance - distanceFt);
            if (d < bestD || (d == bestD && e.hoodAngle < best.hoodAngle)) best = e;
        }
        return best;   // non-null: callers check targetTypeExists() first
    }

    private double[] getUniqueHoodAngles(String targetType) {
        LinkedHashSet<Double> seen = new LinkedHashSet<>();
        for (LookupEntry e : profile.table) {
            if (e.targetType.equals(targetType)) seen.add(e.hoodAngle);
        }
        double[] result = new double[seen.size()];
        int i = 0;
        for (double a : seen) result[i++] = a;
        return result;
    }

    private LookupEntry[] getEntriesForAngle(String targetType, double angle) {
        List<LookupEntry> list = new ArrayList<>();
        for (LookupEntry e : profile.table) {
            if (e.targetType.equals(targetType) && Double.compare(e.hoodAngle, angle) == 0) {
                list.add(e);
            }
        }
        list.sort((a, b) -> Double.compare(a.distance, b.distance));
        return list.toArray(new LookupEntry[0]);
    }

    // =========================================================================
    // Geometry helpers
    // =========================================================================

    /**
     * Rotates the robot-local pivot offset (from the ShotProfile) into the
     * field frame and adds it to the robot center position.
     * Returns [pivotFieldX, pivotFieldY] in feet.
     */
    private double[] pivotToFieldFrame(
            double robotX, double robotY, double robotHeadingDeg) {

        double offsetX_ft = profile.pivotOffsetXIn / 12.0;
        double offsetY_ft = profile.pivotOffsetYIn / 12.0;
        double headingRad = Math.toRadians(robotHeadingDeg);

        double pivotFieldX = robotX + offsetX_ft * Math.cos(headingRad)
                                    - offsetY_ft * Math.sin(headingRad);
        double pivotFieldY = robotY + offsetX_ft * Math.sin(headingRad)
                                    + offsetY_ft * Math.cos(headingRad);

        return new double[]{ pivotFieldX, pivotFieldY };
    }

    /**
     * Adds TURRET_ANGLE_EXCEEDS_LIMITS to warnings if the commanded turret angle
     * falls outside the soft or hard limit band.
     */
    private void checkTurretLimits(double turretAngleRobotDeg, Set<ShooterWarning> warnings) {
        if (turretAngleRobotDeg < turretHardLimitMinDeg
         || turretAngleRobotDeg > turretHardLimitMaxDeg
         || turretAngleRobotDeg < turretSoftLimitMinDeg
         || turretAngleRobotDeg > turretSoftLimitMaxDeg) {
            warnings.add(ShooterWarning.TURRET_ANGLE_EXCEEDS_LIMITS);
        }
    }

    /**
     * Returns a zeroed ShooterOutput carrying only the provided warnings.
     * Used when a fatal input error prevents calculation.
     */
    private static ShooterOutput emptyOutput(ShotMode mode, Set<ShooterWarning> warnings) {
        return new ShooterOutput(0, 0, 0, 0, mode, 0, 0, 0, 0,
                new double[]{0, 0}, warnings);
    }

    /**
     * Normalizes an angle in degrees to the range (-180°, 180°].
     */
    private static double normalizeAngleDeg(double angleDeg) {
        angleDeg = angleDeg % 360.0;
        if (angleDeg >  180.0) angleDeg -= 360.0;
        if (angleDeg <= -180.0) angleDeg += 360.0;
        return angleDeg;
    }
}
