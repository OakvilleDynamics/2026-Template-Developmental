package frc.lib.swerve;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Fixed-size ring buffer of timestamped robot poses, for looking up where the robot was when
 * a camera frame was captured.
 *
 * <p>Write one pose per loop with {@link #add(Pose2d, double)}. {@link #getPoseAtTime(double)}
 * interpolates between the two entries that bracket the requested time, or returns the nearest
 * stored entry when the time is outside the buffered window.
 *
 * <p>At 50 Hz, N entries span (N − 1) × 20 ms between the oldest and newest entries,
 * e.g. 10 entries span 180 ms.
 */
public final class PoseHistory {

    private final Pose2d[] poses;
    private final double[] timestamps;
    private int head = 0;   // next write slot, which is also the oldest entry once full

    /**
     * @param capacity number of poses kept (≥ 2)
     */
    public PoseHistory(int capacity) {
        if (capacity < 2) {
            throw new IllegalArgumentException("PoseHistory: capacity must be ≥ 2, got " + capacity);
        }
        poses      = new Pose2d[capacity];
        timestamps = new double[capacity];
    }

    /**
     * Records a pose, overwriting the oldest entry once the buffer is full.
     *
     * @param pose          robot pose
     * @param timestampSecs FPGA timestamp of the pose, seconds; must not go backward
     */
    public void add(Pose2d pose, double timestampSecs) {
        poses[head]      = pose;
        timestamps[head] = timestampSecs;
        head = (head + 1) % poses.length;
    }

    /**
     * Returns the pose at the given time.
     *
     * <p>Linearly interpolates between the two entries that bracket the requested time. Falls
     * back to the chronologically nearest stored entry if the time is outside the buffered
     * window.
     *
     * @param timestampSecs FPGA timestamp, seconds
     * @return the pose at that time, or empty if nothing has been added yet
     */
    public Optional<Pose2d> getPoseAtTime(double timestampSecs) {
        Pose2d bestPose  = null;
        double bestDelta = Double.MAX_VALUE;
        Pose2d prevPose  = null;
        double prevTs    = 0;

        // Read oldest to newest, starting at head
        for (int i = 0; i < poses.length; i++) {
            int idx = (head + i) % poses.length;
            Pose2d p = poses[idx];
            double t = timestamps[idx];
            if (p == null) { prevPose = null; continue; }

            // Check if this entry and the previous bracket the requested timestamp
            if (prevPose != null && prevTs <= timestampSecs && t >= timestampSecs) {
                double span = t - prevTs;
                double frac = (span > 1e-6) ? (timestampSecs - prevTs) / span : 0.0;
                double x = prevPose.getX()                 + frac * (p.getX()                 - prevPose.getX());
                double y = prevPose.getY()                 + frac * (p.getY()                 - prevPose.getY());
                // Heading takes the shorter way around: 179° → −179° passes through 180°, not 0°
                Rotation2d h = prevPose.getRotation().interpolate(p.getRotation(), frac);
                return Optional.of(new Pose2d(x, y, h));
            }

            // Track nearest entry in case we need to fall back
            double delta = Math.abs(t - timestampSecs);
            if (delta < bestDelta) { bestDelta = delta; bestPose = p; }

            prevPose = p;
            prevTs   = t;
        }

        // Timestamp outside window (or buffer empty) — nearest stored entry
        return Optional.ofNullable(bestPose);
    }
}
