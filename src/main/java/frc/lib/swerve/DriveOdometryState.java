package frc.lib.swerve;

/**
 * Full snapshot of drivetrain motion state, updated every 20ms loop.
 * Read via SwerveDrive.getOdometryState() from any command or subsystem.
 *
 * <h2>Three buckets</h2>
 *
 * <p>{@code encoderState} — derived from wheel encoders + kinematics only.
 *
 * <ul>
 *   <li>Reliable for: short-term linear velocity, distance</li>
 *   <li>Weakness: accumulates error from wheel slip over time</li>
 * </ul>
 *
 * <p>{@code imuState} — derived from the gyro (Pigeon 2.0 through {@code IGyroIO}) only.
 *
 * <ul>
 *   <li>Reliable for: angular velocity, angular acceleration, heading</li>
 *   <li>Weakness: accelerometer drift on linear translation axes</li>
 * </ul>
 *
 * <p>{@code blendedState} — complementary filter combining both sources.
 *
 * <ul>
 *   <li>Linear velocity/accel: encoder weighted alpha, IMU 1 − alpha</li>
 *   <li>Angular velocity/accel: IMU weighted alpha, encoder 1 − alpha</li>
 *   <li>Best general-purpose estimate for most use cases</li>
 * </ul>
 *
 * <p>Blend weight alpha is tunable live from the dashboard: "Drive/Blend Alpha"
 * It is the trust in the better sensor for each quantity, so lowering it also lowers trust in
 * the IMU for rotation. Default: 0.7 (encoder-dominant linear, IMU-dominant angular)
 *
 * <h2>Units</h2>
 *
 * <p>All linear values in meters and m/s (SI internally).
 * All angular values in radians and rad/s.
 * All headings in radians (field-relative, 0 = field forward, CCW positive).
 * centerOfRotation x/y in meters, relative to robot center (0,0).
 */
public class DriveOdometryState {

    // ─────────────────────────────────────────────────────────────────────────
    // Inner class: one bucket of motion state
    // ─────────────────────────────────────────────────────────────────────────

    public static class Bucket {

        /** Linear speed magnitude (m/s) */
        public final double linearVelocityMagnitude;

        /** Direction of velocity vector (radians, field-relative) */
        public final double linearVelocityHeading;

        /** Linear acceleration magnitude (m/s², always ≥ 0; the direction is {@link #linearAccelerationHeading}) */
        public final double linearAccelerationMagnitude;

        /** Direction of acceleration vector (radians, field-relative) */
        public final double linearAccelerationHeading;

        /** Angular rotation rate (rad/s, CCW positive) */
        public final double angularVelocity;

        /** Angular acceleration (rad/s²) */
        public final double angularAcceleration;

        /** Current center of rotation, robot-relative meters from robot center (0,0) */
        public final double[] centerOfRotation;           // [x, y]

        /** Rate of change of CoR position (m/s, robot-relative) */
        public final double[] centerOfRotationVelocity;   // [dx/dt, dy/dt]

        /** Rate of change of CoR velocity (m/s², robot-relative) */
        public final double[] centerOfRotationAcceleration; // [d²x/dt², d²y/dt²]

        public Bucket(
                double linearVelocityMagnitude,
                double linearVelocityHeading,
                double linearAccelerationMagnitude,
                double linearAccelerationHeading,
                double angularVelocity,
                double angularAcceleration,
                double[] centerOfRotation,
                double[] centerOfRotationVelocity,
                double[] centerOfRotationAcceleration) {

            this.linearVelocityMagnitude        = linearVelocityMagnitude;
            this.linearVelocityHeading          = linearVelocityHeading;
            this.linearAccelerationMagnitude    = linearAccelerationMagnitude;
            this.linearAccelerationHeading      = linearAccelerationHeading;
            this.angularVelocity                = angularVelocity;
            this.angularAcceleration            = angularAcceleration;
            this.centerOfRotation               = centerOfRotation;
            this.centerOfRotationVelocity       = centerOfRotationVelocity;
            this.centerOfRotationAcceleration   = centerOfRotationAcceleration;
        }

        /** Safe zeroed bucket — returned before first loop runs */
        public static Bucket zero() {
            return new Bucket(0, 0, 0, 0, 0, 0,
                new double[]{0, 0}, new double[]{0, 0}, new double[]{0, 0});
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // The three buckets + timestamp
    // ─────────────────────────────────────────────────────────────────────────

    public final Bucket encoderState;
    public final Bucket imuState;
    public final Bucket blendedState;

    /** FPGA timestamp of this snapshot (seconds) */
    public final double timestampSeconds;

    public DriveOdometryState(
            Bucket encoderState,
            Bucket imuState,
            Bucket blendedState,
            double timestampSeconds) {
        this.encoderState     = encoderState;
        this.imuState         = imuState;
        this.blendedState     = blendedState;
        this.timestampSeconds = timestampSeconds;
    }

    /** Safe zeroed state — returned before first loop completes */
    public static DriveOdometryState zero() {
        return new DriveOdometryState(Bucket.zero(), Bucket.zero(), Bucket.zero(), 0.0);
    }
}