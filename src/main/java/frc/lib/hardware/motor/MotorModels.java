package frc.lib.hardware.motor;

/**
 * Catalog of approved FRC motors with vendor-datasheet specifications.
 * Used by MechanismUnit.FF to derive feed-forward voltages from first principles
 * rather than empirical calibration constants.
 *
 * <h2>How to use</h2>
 *
 * <p>Pass a MotorModel constant as the first argument to any MechanismUnit.FF factory:
 *
 * <pre>{@code
 * MechanismUnit.FF.rotatingArm(MotorModels.NEO, gearRatio, ...)
 * MechanismUnit.FF.multiStageElevator(MotorModels.KRAKEN_X60, gearRatio, ...)
 * }</pre>
 *
 * <h2>How to verify specs</h2>
 *
 * <p>Before competition, cross-check each constant against the current vendor
 * datasheet. Motor specs occasionally change between manufacturing runs.
 * Source URLs are noted per constant below.
 *
 * <h2>Adding new motors</h2>
 *
 * <p>Add a new public static final MotorModel field following the pattern below.
 * All spec values must come from the official vendor datasheet, not derived
 * or estimated. If a value is uncertain, leave a // TODO comment.
 *
 * <h2>Derived values</h2>
 *
 * <p>MotorModel computes the following at construction — no need to supply them:
 *
 * <pre>{@code
 * kT          = stallTorqueNm / stallCurrentA       (N·m per amp)
 * resistance  = 12.0 / stallCurrentA                (Ω, at 12V nominal)
 * kE          = 12.0 / (freeSpeedRpm × 2π/60)       (V·s/rad, back-EMF constant)
 * }</pre>
 *
 * <h2>FF voltage formula</h2>
 *
 * <p>For a gravity or spring load requiring torque τ_mech at the mechanism shaft:
 *
 * <pre>{@code
 * V_ff = τ_mech × 12V / (gearRatio × stallTorqueNm)
 * }</pre>
 *
 * <p>This reduces to τ_mech × R / kT / gearRatio, using the motor's 12V
 * rated stall point. On-controller kV (Tier 1) handles dynamic back-EMF;
 * these factories cover the static/quasi-static load component only.
 *
 * <p>All spec values are at 12V nominal unless otherwise noted.
 */
public final class MotorModels {

    // No instances
    private MotorModels() {}

    // =========================================================================
    // MotorModel — data class
    // =========================================================================

    /**
     * Specifications for a single motor model.
     * All values at 12V nominal from official vendor datasheets.
     */
    public static final class MotorModel {

        /** Human-readable motor name (e.g. "Kraken X60"). */
        public final String name;

        /** Peak torque at stall (N·m). From vendor datasheet at 12V. */
        public final double stallTorqueNm;

        /** Current draw at stall (A). From vendor datasheet at 12V. */
        public final double stallCurrentA;

        /** No-load speed (RPM). From vendor datasheet at 12V. */
        public final double freeSpeedRpm;

        /** No-load current draw (A). From vendor datasheet at 12V. */
        public final double freeCurrentA;

        // ── Derived ───────────────────────────────────────────────────────────

        /** Torque constant: stallTorqueNm / stallCurrentA  (N·m/A) */
        public final double kT;

        /** Winding resistance: 12.0 / stallCurrentA  (Ω) */
        public final double resistance;

        /** Back-EMF constant: 12.0 / (freeSpeedRpm × 2π/60)  (V·s/rad) */
        public final double kE;

        public MotorModel(String name, double stallTorqueNm, double stallCurrentA,
                          double freeSpeedRpm, double freeCurrentA) {
            this.name          = name;
            this.stallTorqueNm = stallTorqueNm;
            this.stallCurrentA = stallCurrentA;
            this.freeSpeedRpm  = freeSpeedRpm;
            this.freeCurrentA  = freeCurrentA;

            this.kT         = stallTorqueNm / stallCurrentA;
            this.resistance = 12.0 / stallCurrentA;
            this.kE         = 12.0 / (freeSpeedRpm * (2.0 * Math.PI / 60.0));
        }

        @Override
        public String toString() {
            return String.format(
                "%s [stallτ=%.3fN·m, stallI=%.0fA, freeRPM=%.0f, kT=%.5fN·m/A, R=%.4fΩ]",
                name, stallTorqueNm, stallCurrentA, freeSpeedRpm, kT, resistance);
        }
    }

    // =========================================================================
    // CTRE motors
    // =========================================================================

    /**
     * CTRE Kraken X60 (FOC-capable, used in drive and steer on this robot).
     * FOC values, because CTREMotor always requests FOC.
     * Source: https://docs.wcproducts.com/welcome/electronics/kraken-x60/kraken-x60-motor/overview-and-features/motor-performance
     * Verify: stall torque 9.37 N·m, stall current 483 A, free speed 5800 RPM.
     */
    public static final MotorModel KRAKEN_X60 = new MotorModel(
        "Kraken X60", 9.37, 483, 5800, 2.0);

    /**
     * CTRE Kraken X44 (compact form factor, same controller as X60).
     * FOC values, because CTREMotor always requests FOC.
     * Source: https://docs.wcproducts.com/welcome/electronics/kraken-x44/kraken-x44-motor/overview-and-features/motor-performance
     * Verify: stall torque 5.01 N·m, stall current 329 A, free speed 7368 RPM.
     */
    public static final MotorModel KRAKEN_X44 = new MotorModel(
        "Kraken X44", 5.01, 329, 7368, 3.0);

    /**
     * CTRE Minion (used for swerve steer on this robot).
     * Source: https://motors.ctr-electronics.com/dyno/dynometer-testing/ (via WPILib DCMotor)
     * Verify: stall torque 3.17 N·m, stall current 211 A, free speed 7704 RPM.
     */
    public static final MotorModel MINION = new MotorModel(
        "Minion", 3.17, 211, 7704, 2.0);

    /**
     * CTRE Falcon 500 (legacy — included for brownfield mechanisms).
     * Source: https://store.ctr-electronics.com/falcon-500/
     * Verify: stall torque 4.69 N·m, stall current 257 A, free speed 6380 RPM.
     */
    public static final MotorModel FALCON_500 = new MotorModel(
        "Falcon 500", 4.69, 257, 6380, 1.5);

    // =========================================================================
    // REV Robotics motors
    // =========================================================================

    /**
     * REV NEO V1.1 (primary mechanism motor; paired with SparkMax or SparkFlex).
     * REV's "empirical" values, measured with a SPARK MAX. For the NEO 2.0 use NEO_2.
     * Source: https://www.revrobotics.com/rev-21-1650/
     * Verify: stall torque 2.6 N·m, stall current 105 A, free speed 5676 RPM.
     */
    public static final MotorModel NEO = new MotorModel(
        "REV NEO", 2.6, 105, 5676, 1.8);

    /**
     * REV NEO 2.0 (replaces the NEO V1.1).
     * REV publishes only "theoretical" stall values for this motor, so they are not directly
     * comparable with the measured NEO values: real stall torque is likely lower, and
     * feed-forward computed from it may come out slightly weak.
     * Source: https://www.revrobotics.com/rev-21-1653/
     * Verify: stall torque 3.75 N·m, stall current 150 A, free speed 5676 RPM.
     */
    public static final MotorModel NEO_2 = new MotorModel(
        "REV NEO 2.0", 3.75, 150, 5676, 1.8);

    /**
     * REV NEO 550 (small/lightweight mechanisms + UltraPlanetary gearbox).
     * Permanent exception — no Nova equivalent for this weight class.
     * Source: https://www.revrobotics.com/rev-21-1651/
     * Verify: stall torque 0.97 N·m, stall current 100 A, free speed 11000 RPM.
     */
    public static final MotorModel NEO_550 = new MotorModel(
        "REV NEO 550", 0.97, 100, 11000, 1.4);

    /**
     * REV NEO Vortex (paired with SparkFlex).
     * Source: https://www.revrobotics.com/rev-21-1652/
     * Verify: stall torque 3.60 N·m, stall current 211 A, free speed 6784 RPM.
     */
    public static final MotorModel NEO_VORTEX = new MotorModel(
        "REV NEO Vortex", 3.60, 211, 6784, 3.6);

    // =========================================================================
    // ThriftyBot motors
    // =========================================================================

    /**
     * ThriftyBot Pulsar 775 (go-forward mechanism motor; paired with Nova controller).
     * Source: https://www.thethriftybot.com/products/pulsar-775
     * Verify: stall torque 3.1 N·m, stall current 189 A, free speed 7500 RPM,
     * free current 2.7 A.
     */
    public static final MotorModel PULSAR_775 = new MotorModel(
        "ThriftyBot Pulsar 775", 3.1, 189, 7500, 2.7);
}
