package frc.lib.control;

import java.util.Arrays;

import frc.lib.control.ff.FF;
import frc.lib.control.ff.IFFProvider;
import frc.lib.hardware.motor.MotorIOConfig;
import frc.lib.hardware.motor.MotorVendor;

import org.wpilib.hardware.bus.CANPort;

/**
 * Immutable configuration object for a MechanismUnit. Build one with the
 * inner Builder, then pass it to MechanismUnit.create().
 *
 * <h2>Unit contract at this interface</h2>
 *
 * <ul>
 *   <li><b>Position</b>: degrees (mechanism shaft, after gear ratio)</li>
 *   <li><b>Velocity</b>: rotations/second (mechanism shaft)</li>
 *   <li><b>Feed-forward</b>: volts</li>
 *   <li><b>Duty cycle</b>: -1.0 to 1.0</li>
 *   <li><b>Current</b>: amps</li>
 *   <li><b>Time / ramp rate</b>: seconds</li>
 * </ul>
 *
 * <h2>Gear ratio convention</h2>
 *
 * <p>gearRatio = motor rotations per mechanism shaft rotation:
 *
 * <ul>
 *   <li>A 10:1 reduction → {@code gearRatio = 10.0}</li>
 *   <li>A 1:2 upduction → {@code gearRatio = 0.5}</li>
 * </ul>
 *
 * <p>This matches the Phoenix 6 SensorToMechanismRatio convention.
 * Applied internally per vendor; all setpoints and feedback are in
 * mechanism-shaft units at the public API layer.
 *
 * <h2>Soft limits</h2>
 *
 * <p>softLimitForwardDeg / softLimitReverseDeg use Double.NaN to mean "disabled".
 * Converted to rotations internally before being written to motor controllers.
 *
 * <h2>Follower rules</h2>
 *
 * <ul>
 *   <li>{@code canIds[0]} — always the leader</li>
 *   <li>{@code canIds[1..n]} — followers; all must be the same vendor as the leader</li>
 *   <li>{@code followerInverted[]} — parallel to canIds[1..n]; true = opposite direction</li>
 * </ul>
 *
 * <p>Mixed-vendor mechanisms are not supported and will throw at factory time.
 *
 * <h2>Feed-forward</h2>
 *
 * <p>Tier 1 (on-controller kS/kV/kA): in the pid[] array at indices 3/4/5.
 * Tier 2 (Rio-computed, self-contained): tier2FF lambda.
 * Tier 3 (Rio-computed, cross-system): tier3FF lambda.
 * See IFFProvider.java for full documentation and examples.
 * Physics-based factories: FF.rotatingArm(), multiStageElevator(),
 * pivotingElevator(), springTurret(), gyroscopicTurret().
 * Convenience factory for no-FF case: MechanismConfig.noFF().
 *
 * <h2>Motion profile</h2>
 *
 * <p>Set motionCruiseVelocityRps &gt; 0 to activate motion profiling:
 *
 * <ul>
 *   <li><b>CTRE</b>: MotionMagic (trapezoidal; set motionJerkRpss3 &gt; 0 for S-curve)</li>
 *   <li><b>REV</b>: MAXMotion</li>
 *   <li><b>Nova</b>: software setpoint step-limiter using motionAccelerationRpss</li>
 * </ul>
 *
 * <p>Leave at 0 to use raw closed-loop without profile (velocity control
 * typically does not need a cruise velocity, only acceleration).
 */
public final class MechanismConfig {

    // ── Identity ──────────────────────────────────────────────────────────────

    /**
     * Human-readable mechanism name. Used as DataLog path prefix and
     * dashboard namespace. Example: "Shooter", "Elevator", "Wrist".
     */
    public final String name;

    // ── Motor roster ──────────────────────────────────────────────────────────

    /** CAN IDs. Index 0 = leader; indices 1..n = followers. */
    public final int[] canIds;

    /** Vendor for each motor, parallel to canIds. All must be identical. */
    public final MotorVendor[] vendors;

    /**
     * Whether each follower is inverted relative to its designated leader.
     * Length = canIds.length - 1. Parallel to followerModes and followerLeaderIndices.
     */
    public final boolean[] followerInverted;

    /**
     * Follow mode per follower. Length = canIds.length - 1.
     * Index 0 = first follower (canIds[1]), etc.
     * Use withFollowMode() to set all followers to the same mode,
     * or withFollowerConfig() for per-follower topology.
     */
    public final MotorConstants.FollowMode[] followerModes;

    /**
     * Leader index per follower (0-based index into canIds[]).
     * Length = canIds.length - 1. Parallel to followerModes.
     *
     * <p>0 = follows the main leader (canIds[0]) — the default for all followers.
     * N = follows canIds[N], enabling follower-of-follower topologies.
     *
     * <p>Example 4-motor topology:
     *
     * <pre>{@code
     * canIds = {10, 11, 12, 13}
     * followerLeaderIndices = {0, 0, 2}
     * → 11 follows 10, 12 follows 10, 13 follows canIds[2]=12
     * }</pre>
     */
    public final int[] followerLeaderIndices;

    // ── Mechanical ────────────────────────────────────────────────────────────

    /**
     * Motor rotations per mechanism shaft rotation. >1 = speed reduction.
     * Applied via SensorToMechanismRatio (CTRE), conversion factors (REV),
     * or manual scaling (Nova). Default: 1.0 (direct drive).
     */
    public final double gearRatio;

    /** Invert leader motor output direction. Default: false. */
    public final boolean inverted;

    // ── PID gains ─────────────────────────────────────────────────────────────

    /**
     * On-controller PID/FF gains, in order:
     *
     * <ul>
     *   <li>{@code kP}: proportional gain</li>
     *   <li>{@code kI}: integral gain</li>
     *   <li>{@code kD}: derivative gain</li>
     *   <li>{@code kS}: static friction voltage (volts) — kick to overcome stiction</li>
     *   <li>{@code kV}: velocity feed-forward (volts per RPS) — back-EMF compensation</li>
     *   <li>{@code kA}: acceleration feed-forward (volts per RPS²) — inertia compensation</li>
     * </ul>
     *
     * <p>All run on the motor controller. kA availability varies by vendor.
     * Live-tunable from the dashboard during development.
     */
    public final double[] pid;

    // ── Soft limits ───────────────────────────────────────────────────────────

    /**
     * Forward soft limit (degrees, mechanism shaft). Double.NaN = disabled.
     * Motor output is cut to neutral if position exceeds this and a forward
     * command is applied.
     */
    public final double softLimitForwardDeg;

    /** Reverse soft limit (degrees, mechanism shaft). Double.NaN = disabled. */
    public final double softLimitReverseDeg;

    // ── Current limits ────────────────────────────────────────────────────────

    /**
     * Maximum supply (input) current in amps. Protects breakers.
     * CTRE: SupplyCurrentLimit. REV: SmartCurrentLimit. Nova: current limit.
     */
    public final double supplyCurrentLimitAmps;

    /**
     * Maximum stator (output) current in amps. Controls torque / prevents slip.
     * CTRE only: StatorCurrentLimit. Ignored by REV and Nova implementations.
     */
    public final double statorCurrentLimitAmps;

    // ── Ramp rates ────────────────────────────────────────────────────────────

    /**
     * Seconds from zero to full output for open-loop (duty cycle) control.
     * 0 = no ramp. Applied as hardware ramp where supported (CTRE, REV).
     * Nova falls back to software ramp in the abstract base.
     */
    public final double openLoopRampSecs;

    /**
     * Seconds from zero to full output for closed-loop control.
     * 0 = no ramp. Applied as hardware ramp where supported.
     */
    public final double closedLoopRampSecs;

    // ── Motion profile (soft start for closed-loop) ───────────────────────────

    /**
     * Maximum cruise velocity for motion profile (mechanism shaft RPS).
     * 0 = motion profile disabled; raw closed-loop used instead.
     * Set > 0 to activate MotionMagic (CTRE), MAXMotion (REV), or
     * software step-limiter (Nova).
     */
    public final double motionCruiseVelocityRps;

    /** Maximum acceleration for motion profile (mechanism shaft RPS²). */
    public final double motionAccelerationRpss;

    /**
     * Jerk limit for CTRE MotionMagic S-curve profile (mechanism shaft RPS³).
     * 0 = trapezoidal profile (no jerk limiting).
     * Ignored by REV and Nova implementations.
     */
    public final double motionJerkRpss3;

    // ── Feed-forward lambdas ──────────────────────────────────────────────────

    /**
     * Tier-2 feed-forward: Rio-computed, self-contained.
     * Receives (positionDeg, velocityRps, accelRpss) — all from this mechanism.
     * Must not capture external subsystem state. Default: noFF() — returns 0.
     * See IFFProvider.java for examples and MechanismConfig.armFF() / elevatorFF()
     * for convenience factories.
     */
    public final IFFProvider tier2FF;

    /**
     * Tier-3 feed-forward: Rio-computed, may capture external subsystem references.
     * Same signature as tier-2. External references should be captured via lambda
     * closure at construction time in RobotContainer.
     * Default: noFF() — returns 0.
     */
    public final IFFProvider tier3FF;

    // ── Setpoint tracking ─────────────────────────────────────────────────────

    /**
     * Tolerance used by MechanismUnit.isAtSetpoint().
     * For position mechanisms: degrees (mechanism shaft).
     * For velocity mechanisms: rotations/second (mechanism shaft).
     * Default: 0.0 (disabled — isAtSetpoint() always returns false until set).
     */
    public final double setpointDeadband;

    // ── Neutral behavior ──────────────────────────────────────────────────────

    /**
     * true = brake mode (resist movement when not commanded).
     * false = coast mode. Default: true.
     */
    public final boolean brakeOnNeutral;

    // ── Encoder sync (ENCODER_SYNC follow mode only) ──────────────────────────

    /**
     * Error threshold before sync correction activates (rotations, mechanism shaft).
     * Default: MotorConstants.ENCODER_SYNC_DEADBAND_ROT
     */
    public final double encoderSyncDeadbandRot;

    /**
     * Proportional gain for sync correction (duty cycle per rotation of error).
     * Output clamped to [-1.0, 1.0]. Default: MotorConstants.ENCODER_SYNC_KP_DEFAULT
     */
    public final double encoderSyncKp;

    // ── End-of-travel stall detection thresholds ──────────────────────────────
    //
    // A travel limit latches when BOTH conditions hold simultaneously for
    // stallDetectionCycles consecutive loops:
    //   detectionCurrent >= threshold  AND  |velocity| <= threshold
    //
    // Double.NaN = disabled for any individual threshold field.
    // Follower threshold fields fall back to their corresponding lead values
    // when left at NaN — call withFollowerTravelLimits() only when the two
    // sides need different sensitivity (e.g. different mechanical loads).

    /** Minimum detection current (amps) to register a lower-limit stall on the lead motor. */
    public final double leadLowerCurrentAmps;
    /** Maximum |velocity| (RPS) to register a lower-limit stall on the lead motor. */
    public final double leadLowerMaxSpeedRps;
    /** Minimum detection current (amps) to register an upper-limit stall on the lead motor. */
    public final double leadUpperCurrentAmps;
    /** Maximum |velocity| (RPS) to register an upper-limit stall on the lead motor. */
    public final double leadUpperMaxSpeedRps;

    /**
     * Lower-limit current threshold for the ENCODER_SYNC follower.
     * Double.NaN = inherit leadLowerCurrentAmps.
     */
    public final double followerLowerCurrentAmps;
    /**
     * Lower-limit speed threshold for the ENCODER_SYNC follower.
     * Double.NaN = inherit leadLowerMaxSpeedRps.
     */
    public final double followerLowerMaxSpeedRps;
    /**
     * Upper-limit current threshold for the ENCODER_SYNC follower.
     * Double.NaN = inherit leadUpperCurrentAmps.
     */
    public final double followerUpperCurrentAmps;
    /**
     * Upper-limit speed threshold for the ENCODER_SYNC follower.
     * Double.NaN = inherit leadUpperMaxSpeedRps.
     */
    public final double followerUpperMaxSpeedRps;

    /**
     * Number of consecutive loops both stall conditions must hold before a limit latches.
     * Default: 3 (~60ms at 50Hz). Increase to reduce false positives.
     */
    public final int stallDetectionCycles;

    /**
     * Encoder value (degrees, mechanism shaft) written to both sides after homing completes.
     * Double.NaN = 0 degrees.
     */
    public final double homingZeroOffsetDeg;

    /**
     * Motor attached to each ThriftyBot Nova (NEO, MINION, PULSAR, or BRUSHED).
     * Required for THRIFTYBOT_NOVA — the Nova is constructed for this motor and
     * ConfigVerifier checks it reads back, since a wrong motor type is a known
     * silent-failure mode. Ignored (null) for other vendors.
     */
    public final MotorIOConfig.NovaMotorType novaMotorType;

    /** SystemCore CAN port every motor in this mechanism is wired to. Default CAN_S0. */
    public final CANPort canPort;

    // ── CAN signals (CTRE only) ───────────────────────────────────────────────

    /** Status signal rate for velocity/position/current/voltage (Hz). Default 250. */
    public final double  signalUpdateHz;
    /** Status signal rate for temperature (Hz). Default 4. */
    public final double  tempSignalUpdateHz;
    /** Silence un-registered signals. Default false — flip after on-robot validation. */
    public final boolean optimizeCanUtilization;

    // ─────────────────────────────────────────────────────────────────────────
    // Convenience FF factory
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * FF provider that always returns zero.
     * Use for flat mechanisms with no gravity component, or when
     * tier-2/3 feed-forward is not needed.
     *
     * <p>For physics-based gravity and spring compensation, use the factories in
     * {@link FF}: rotatingArm(), multiStageElevator(), pivotingElevator(),
     * springTurret(), gyroscopicTurret().
     */
    public static IFFProvider noFF() {
        return FF.none();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Derived hardware configs
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Hardware config for motor {@code index} (0 = leader, 1..n = followers).
     *
     * <p>The leader gets every setting. Followers get the same gear ratio, current
     * limits, neutral mode and CAN signal rates with their own CAN ID, and no
     * gains, soft limits, or motion profile — those only matter on the controller
     * running the closed loop. Only ENCODER_SYNC followers get an inversion
     * setting; a MECHANICAL follower's direction comes from IMotorIO.follow().
     */
    public MotorIOConfig motorConfig(int index) {
        if (index < 0 || index >= canIds.length)
            throw new IllegalArgumentException("MechanismConfig '" + name + "': motor index "
                                               + index + " out of range for " + canIds.length + " motors");
        MotorIOConfig.Builder b = MotorIOConfig.builder(canIds[index], vendors[index])
            .withBrakeOnNeutral(brakeOnNeutral)
            .withGearRatio(gearRatio)
            .withCurrentLimits(supplyCurrentLimitAmps, statorCurrentLimitAmps)
            .withRampRates(openLoopRampSecs, closedLoopRampSecs)
            .withCanSignals(signalUpdateHz, tempSignalUpdateHz, optimizeCanUtilization)
            .withNovaMotorType(novaMotorType)
            .withCanPort(canPort);
        if (index == 0) {
            b.withInverted(inverted)
             .withGains(pid)
             .withSoftLimits(softLimitReverseDeg / 360.0, softLimitForwardDeg / 360.0)
             .withMotionProfile(motionCruiseVelocityRps, motionAccelerationRpss, motionJerkRpss3);
        } else if (followModeOf(index) == MotorConstants.FollowMode.ENCODER_SYNC) {
            b.withInverted(isFollowerInverted(index));
        }
        return b.build();
    }

    /** Whether motor {@code index} (1..n) is inverted relative to its leader. */
    public boolean isFollowerInverted(int index) {
        return index - 1 < followerInverted.length && followerInverted[index - 1];
    }

    /** canIds[] index of the motor that motor {@code index} (1..n) tracks. */
    public int followerLeaderIndexOf(int index) {
        return index - 1 < followerLeaderIndices.length ? followerLeaderIndices[index - 1] : 0;
    }

    /** Follow mode of motor {@code index} (1..n). NONE when unspecified. */
    public MotorConstants.FollowMode followModeOf(int index) {
        return index - 1 < followerModes.length
            ? followerModes[index - 1] : MotorConstants.FollowMode.NONE;
    }

    /** Short roster description, e.g. "2× REV SparkMax | CAN [20, 21]". */
    @Override
    public String toString() {
        return canIds.length + "× " + vendors[0].displayName + " | CAN " + Arrays.toString(canIds);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Private constructor — use Builder
    // ─────────────────────────────────────────────────────────────────────────

    private MechanismConfig(Builder b) {
        this.name                    = b.name;
        this.canIds                  = b.canIds;
        this.vendors                 = b.vendors;
        this.followerInverted        = b.followerInverted;
        this.followerModes           = b.followerModes;
        this.followerLeaderIndices   = b.followerLeaderIndices;
        this.gearRatio               = b.gearRatio;
        this.inverted                = b.inverted;
        this.pid                     = b.pid;
        this.softLimitForwardDeg     = b.softLimitForwardDeg;
        this.softLimitReverseDeg     = b.softLimitReverseDeg;
        this.supplyCurrentLimitAmps  = b.supplyCurrentLimitAmps;
        this.statorCurrentLimitAmps  = b.statorCurrentLimitAmps;
        this.openLoopRampSecs        = b.openLoopRampSecs;
        this.closedLoopRampSecs      = b.closedLoopRampSecs;
        this.motionCruiseVelocityRps = b.motionCruiseVelocityRps;
        this.motionAccelerationRpss  = b.motionAccelerationRpss;
        this.motionJerkRpss3         = b.motionJerkRpss3;
        this.tier2FF                 = b.tier2FF;
        this.tier3FF                 = b.tier3FF;
        this.setpointDeadband        = b.setpointDeadband;
        this.brakeOnNeutral          = b.brakeOnNeutral;
        this.encoderSyncDeadbandRot  = b.encoderSyncDeadbandRot;
        this.encoderSyncKp           = b.encoderSyncKp;
        this.leadLowerCurrentAmps    = b.leadLowerCurrentAmps;
        this.leadLowerMaxSpeedRps    = b.leadLowerMaxSpeedRps;
        this.leadUpperCurrentAmps    = b.leadUpperCurrentAmps;
        this.leadUpperMaxSpeedRps    = b.leadUpperMaxSpeedRps;
        this.followerLowerCurrentAmps = b.followerLowerCurrentAmps;
        this.followerLowerMaxSpeedRps = b.followerLowerMaxSpeedRps;
        this.followerUpperCurrentAmps = b.followerUpperCurrentAmps;
        this.followerUpperMaxSpeedRps = b.followerUpperMaxSpeedRps;
        this.stallDetectionCycles    = b.stallDetectionCycles;
        this.homingZeroOffsetDeg     = b.homingZeroOffsetDeg;
        this.novaMotorType           = b.novaMotorType;
        this.canPort                 = b.canPort;
        this.signalUpdateHz          = b.signalUpdateHz;
        this.tempSignalUpdateHz      = b.tempSignalUpdateHz;
        this.optimizeCanUtilization  = b.optimizeCanUtilization;
    }

    /**
     * Copy every field into a new Builder — e.g. to swap in a combined tier-3
     * FF without losing travel limits, homing, or other settings.
     */
    public Builder toBuilder() {
        Builder b = new Builder(name, canIds, vendors);
        b.followerInverted         = followerInverted;
        b.followerModes            = followerModes;
        b.followerLeaderIndices    = followerLeaderIndices;
        b.gearRatio                = gearRatio;
        b.inverted                 = inverted;
        b.pid                      = pid;
        b.softLimitForwardDeg      = softLimitForwardDeg;
        b.softLimitReverseDeg      = softLimitReverseDeg;
        b.supplyCurrentLimitAmps   = supplyCurrentLimitAmps;
        b.statorCurrentLimitAmps   = statorCurrentLimitAmps;
        b.openLoopRampSecs         = openLoopRampSecs;
        b.closedLoopRampSecs       = closedLoopRampSecs;
        b.motionCruiseVelocityRps  = motionCruiseVelocityRps;
        b.motionAccelerationRpss   = motionAccelerationRpss;
        b.motionJerkRpss3          = motionJerkRpss3;
        b.tier2FF                  = tier2FF;
        b.tier3FF                  = tier3FF;
        b.setpointDeadband         = setpointDeadband;
        b.brakeOnNeutral           = brakeOnNeutral;
        b.encoderSyncDeadbandRot   = encoderSyncDeadbandRot;
        b.encoderSyncKp            = encoderSyncKp;
        b.leadLowerCurrentAmps     = leadLowerCurrentAmps;
        b.leadLowerMaxSpeedRps     = leadLowerMaxSpeedRps;
        b.leadUpperCurrentAmps     = leadUpperCurrentAmps;
        b.leadUpperMaxSpeedRps     = leadUpperMaxSpeedRps;
        b.followerLowerCurrentAmps = followerLowerCurrentAmps;
        b.followerLowerMaxSpeedRps = followerLowerMaxSpeedRps;
        b.followerUpperCurrentAmps = followerUpperCurrentAmps;
        b.followerUpperMaxSpeedRps = followerUpperMaxSpeedRps;
        b.stallDetectionCycles     = stallDetectionCycles;
        b.homingZeroOffsetDeg      = homingZeroOffsetDeg;
        b.novaMotorType            = novaMotorType;
        b.canPort                  = canPort;
        b.signalUpdateHz           = signalUpdateHz;
        b.tempSignalUpdateHz       = tempSignalUpdateHz;
        b.optimizeCanUtilization   = optimizeCanUtilization;
        return b;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Builder
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Fluent builder for MechanismConfig.
     *
     * <p>Required: name, canIds, vendors.
     * All other fields have safe defaults appropriate for a single-motor mechanism
     * with no profile, no soft limits, and no feed-forward.
     *
     * <p>Example — single CTRE leader, arm with gravity compensation:
     * <pre>{@code
     * MechanismConfig cfg = new MechanismConfig.Builder(
     *         "Shoulder", new int[]{ 15 }, MotorVendor.CTRE_TALONFX)
     *     .withGearRatio(100.0)
     *     .withPID(new double[]{ 0.5, 0, 0.01, 0.15, 0.12, 0 })
     *     .withMotionProfile(80, 200, 0)
     *     .withSoftLimits(-10.0, 220.0)
     *     .withCurrentLimits(40, 80)
     *     .withTier2FF(FF.rotatingArm(
     *         MotorModels.NEO, 100.0, 3.5, 12.0, new double[0], new double[0], null))
     *     .build();
     * }</pre>
     *
     * <p>Example — two REV SparkMax followers (mechanical), vertical elevator:
     * <pre>{@code
     * MechanismConfig cfg = new MechanismConfig.Builder(
     *         "Elevator", new int[]{ 20, 21 }, MotorVendor.REV_SPARKMAX)
     *     .withFollowMode(MotorConstants.FollowMode.MECHANICAL, new boolean[]{ false })
     *     .withGearRatio(20.0)
     *     .withPID(new double[]{ 0.1, 0, 0, 0.1, 0, 0 })
     *     .withMotionProfile(40, 80, 0)
     *     .withTier3FF(FF.multiStageElevator(
     *         MotorModels.NEO, 20.0, 0.75, 8.0, new double[0], 0.0, 0.0,
     *         new double[0], null, () -> 90.0))
     *     .build();
     * }</pre>
     */
    public static class Builder {

        // Required
        private final String name;
        private final int[] canIds;
        private final MotorVendor[] vendors;

        // Optional — defaults
        private boolean[] followerInverted             = new boolean[0];
        private MotorConstants.FollowMode[] followerModes        = new MotorConstants.FollowMode[0];
        private int[] followerLeaderIndices            = new int[0];
        private double gearRatio                  = 1.0;
        private boolean inverted                  = false;
        private double[] pid                      = { 0, 0, 0, 0, 0, 0 };
        private double softLimitForwardDeg        = Double.NaN;
        private double softLimitReverseDeg        = Double.NaN;
        private double supplyCurrentLimitAmps     = 40.0;
        private double statorCurrentLimitAmps     = 60.0;
        private double openLoopRampSecs           = 0.0;
        private double closedLoopRampSecs         = 0.0;
        private double motionCruiseVelocityRps    = 0.0;
        private double motionAccelerationRpss     = 0.0;
        private double motionJerkRpss3            = 0.0;
        private IFFProvider tier2FF                = noFF();
        private IFFProvider tier3FF                = noFF();
        private double setpointDeadband           = 0.0;
        private boolean brakeOnNeutral            = true;
        private double encoderSyncDeadbandRot     = MotorConstants.ENCODER_SYNC_DEADBAND_ROT;
        private double encoderSyncKp              = MotorConstants.ENCODER_SYNC_KP_DEFAULT;
        private double leadLowerCurrentAmps       = Double.NaN;
        private double leadLowerMaxSpeedRps       = Double.NaN;
        private double leadUpperCurrentAmps       = Double.NaN;
        private double leadUpperMaxSpeedRps       = Double.NaN;
        private double followerLowerCurrentAmps   = Double.NaN;
        private double followerLowerMaxSpeedRps   = Double.NaN;
        private double followerUpperCurrentAmps   = Double.NaN;
        private double followerUpperMaxSpeedRps   = Double.NaN;
        private int    stallDetectionCycles       = 3;
        private double homingZeroOffsetDeg        = Double.NaN;
        private MotorIOConfig.NovaMotorType novaMotorType = null;
        private CANPort canPort                   = CANPort.CAN_S0;
        private double  signalUpdateHz            = 250.0;
        private double  tempSignalUpdateHz        = 4.0;
        private boolean optimizeCanUtilization    = false;

        /**
         * @param name    mechanism name — used for logging and dashboard
         * @param canIds  CAN IDs: index 0 = leader, 1..n = followers
         * @param vendors vendor per motor, parallel to canIds; all must match
         */
        public Builder(String name, int[] canIds, MotorVendor[] vendors) {
            if (name == null || name.isEmpty())
                throw new IllegalArgumentException("MechanismConfig: name must not be empty");
            if (canIds == null || canIds.length == 0)
                throw new IllegalArgumentException("MechanismConfig: canIds must not be empty");
            if (vendors == null || vendors.length != canIds.length)
                throw new IllegalArgumentException(
                    "MechanismConfig: vendors[] must be same length as canIds[]");
            for (int i = 1; i < vendors.length; i++) {
                if (vendors[i] != vendors[0])
                    throw new IllegalArgumentException(
                        "MechanismConfig '" + name + "': mixed vendors are not supported. "
                        + "Motor 0 is " + vendors[0] + " but motor " + i + " is " + vendors[i]
                        + ". All motors in a mechanism must use the same vendor.");
            }
            this.name    = name;
            this.canIds  = canIds;
            this.vendors = vendors;
        }

        /**
         * Convenience constructor — every motor uses the same vendor.
         * Swapping the mechanism to another vendor is a change to this one argument.
         */
        public Builder(String name, int[] canIds, MotorVendor vendor) {
            this(name, canIds, sameVendor(vendor, canIds == null ? 0 : canIds.length));
        }

        private static MotorVendor[] sameVendor(MotorVendor vendor, int count) {
            MotorVendor[] v = new MotorVendor[count];
            Arrays.fill(v, vendor);
            return v;
        }

        /**
         * Convenience method — sets all followers to the same follow mode with
         * all following canIds[0] (the main leader). Use for simple 1-leader topologies.
         *
         * <p>For mixed-mode or follower-of-follower topologies, use withFollowerConfig().
         *
         * @param mode             follow mode applied to every follower
         * @param followerInverted inversion per follower, parallel to canIds[1..n]
         */
        public Builder withFollowMode(MotorConstants.FollowMode mode, boolean[] followerInverted) {
            int count = canIds.length - 1;
            this.followerInverted       = followerInverted;
            this.followerModes          = new MotorConstants.FollowMode[count];
            this.followerLeaderIndices  = new int[count];
            for (int i = 0; i < count; i++) {
                this.followerModes[i]         = mode;
                this.followerLeaderIndices[i] = 0;  // all follow canIds[0]
            }
            return this;
        }

        /**
         * Full per-follower topology configuration.
         * Use when followers have different modes or a follower must follow another
         * follower rather than the main leader.
         *
         * <p>All three arrays must be the same length = canIds.length - 1.
         *
         * @param modes              follow mode per follower
         * @param followerInverted   inversion per follower
         * @param leaderIndices      0-based index into canIds[] that each follower tracks.
         *                           0 = main leader. N = canIds[N] (follower-of-follower).
         */
        public Builder withFollowerConfig(MotorConstants.FollowMode[] modes,
                                          boolean[] followerInverted,
                                          int[] leaderIndices) {
            int count = canIds.length - 1;
            if (modes.length != count || followerInverted.length != count
                    || leaderIndices.length != count)
                throw new IllegalArgumentException(
                    "MechanismConfig '" + name + "': withFollowerConfig arrays must each have "
                    + "length canIds.length - 1 (" + count + ").");
            for (int i = 0; i < count; i++) {
                if (leaderIndices[i] < 0 || leaderIndices[i] >= canIds.length)
                    throw new IllegalArgumentException(
                        "MechanismConfig '" + name + "': followerLeaderIndices[" + i + "] = "
                        + leaderIndices[i] + " is out of range for canIds length "
                        + canIds.length + ".");
                if (leaderIndices[i] == i + 1)
                    throw new IllegalArgumentException(
                        "MechanismConfig '" + name + "': followerLeaderIndices[" + i
                        + "] points to itself (canIds[" + (i + 1) + "]).");
            }
            this.followerModes         = modes;
            this.followerInverted      = followerInverted;
            this.followerLeaderIndices = leaderIndices;
            return this;
        }

        /** Motor rotations per mechanism shaft rotation. >1 = reduction. */
        public Builder withGearRatio(double ratio) {
            this.gearRatio = ratio;
            return this;
        }

        /** Invert leader output direction. */
        public Builder withInverted(boolean inverted) {
            this.inverted = inverted;
            return this;
        }

        /**
         * Set on-controller PID/FF gains.
         *
         * @param pid { kP, kI, kD, kS, kV, kA }
         */
        public Builder withPID(double[] pid) {
            if (pid == null || pid.length != 6)
                throw new IllegalArgumentException(
                    "MechanismConfig: pid[] must have exactly 6 elements {kP, kI, kD, kS, kV, kA}");
            this.pid = pid;
            return this;
        }

        /**
         * Set position soft limits (degrees, mechanism shaft).
         * Pass Double.NaN for either value to leave it disabled.
         *
         * @param reverseDeg lower bound (most negative position); must be below
         *                   {@code forwardDeg} when both are set
         * @param forwardDeg upper bound (most positive position)
         * @return this builder
         */
        public Builder withSoftLimits(double reverseDeg, double forwardDeg) {
            // NaN compares false, so a disabled side never trips this
            if (reverseDeg >= forwardDeg)
                throw new IllegalArgumentException(String.format(
                    "MechanismConfig '%s': reverse soft limit (%.2f°) must be below forward (%.2f°)",
                    name, reverseDeg, forwardDeg));
            this.softLimitReverseDeg = reverseDeg;
            this.softLimitForwardDeg = forwardDeg;
            return this;
        }

        /**
         * Set current limits.
         *
         * @param supplyAmps supply (input) current limit — protects breakers
         * @param statorAmps stator (output) current limit — CTRE only, controls torque
         */
        public Builder withCurrentLimits(double supplyAmps, double statorAmps) {
            this.supplyCurrentLimitAmps = supplyAmps;
            this.statorCurrentLimitAmps = statorAmps;
            return this;
        }

        /**
         * Set ramp rates.
         *
         * @param openLoopSecs   seconds 0→full for duty cycle (0 = no ramp)
         * @param closedLoopSecs seconds 0→full for closed-loop (0 = no ramp)
         */
        public Builder withRampRates(double openLoopSecs, double closedLoopSecs) {
            this.openLoopRampSecs   = openLoopSecs;
            this.closedLoopRampSecs = closedLoopSecs;
            return this;
        }

        /**
         * Enable motion profiling (MotionMagic / MAXMotion / software step-limiter).
         *
         * @param cruiseVelocityRps max cruise velocity (mechanism shaft RPS)
         * @param accelerationRpss  max acceleration (mechanism shaft RPS²)
         * @param jerkRpss3         jerk limit for CTRE S-curve (0 = trapezoidal)
         */
        public Builder withMotionProfile(double cruiseVelocityRps, double accelerationRpss,
                                         double jerkRpss3) {
            this.motionCruiseVelocityRps = cruiseVelocityRps;
            this.motionAccelerationRpss  = accelerationRpss;
            this.motionJerkRpss3         = jerkRpss3;
            return this;
        }

        /**
         * Set tier-2 feed-forward lambda (self-contained, no external subsystem refs).
         * Use MechanismConfig.armFF(), elevatorFF(), or noFF() for common cases.
         */
        public Builder withTier2FF(IFFProvider provider) {
            this.tier2FF = provider;
            return this;
        }

        /**
         * Set tier-3 feed-forward lambda (may close over external subsystem references).
         * Build this lambda in RobotContainer where all subsystem references exist.
         */
        public Builder withTier3FF(IFFProvider provider) {
            this.tier3FF = provider;
            return this;
        }

        /**
         * Set the setpoint tolerance for isAtSetpoint().
         * Position mechanisms: degrees (mechanism shaft).
         * Velocity mechanisms: rotations/second (mechanism shaft).
         * Default: 0.0 (isAtSetpoint() always returns false until this is set).
         */
        public Builder withSetpointDeadband(double deadband) {
            this.setpointDeadband = deadband;
            return this;
        }

        /** Set neutral mode. true = brake, false = coast. Default: true. */
        public Builder withBrakeOnNeutral(boolean brake) {
            this.brakeOnNeutral = brake;
            return this;
        }

        /**
         * Tune ENCODER_SYNC follow parameters.
         *
         * @param deadbandRot error threshold before correction fires (rotations)
         * @param kp          proportional gain (duty cycle per rotation of error)
         */
        public Builder withEncoderSync(double deadbandRot, double kp) {
            this.encoderSyncDeadbandRot = deadbandRot;
            this.encoderSyncKp          = kp;
            return this;
        }

        /**
         * Configure end-of-travel stall detection thresholds for the lead motor.
         * A limit latches when detectionCurrent ≥ minCurrentAmps AND
         * |velocity| ≤ maxSpeedRps simultaneously for stallDetectionCycles loops.
         * Pass Double.NaN for any value to leave that limit disabled.
         *
         * @param lowerCurrentAmps minimum detection current (amps) for lower-limit stall
         * @param lowerMaxSpeedRps maximum |velocity| (RPS) for lower-limit stall
         * @param upperCurrentAmps minimum detection current (amps) for upper-limit stall
         * @param upperMaxSpeedRps maximum |velocity| (RPS) for upper-limit stall
         */
        public Builder withLeadTravelLimits(double lowerCurrentAmps, double lowerMaxSpeedRps,
                                            double upperCurrentAmps, double upperMaxSpeedRps) {
            this.leadLowerCurrentAmps = lowerCurrentAmps;
            this.leadLowerMaxSpeedRps = lowerMaxSpeedRps;
            this.leadUpperCurrentAmps = upperCurrentAmps;
            this.leadUpperMaxSpeedRps = upperMaxSpeedRps;
            return this;
        }

        /**
         * Configure separate end-of-travel stall detection thresholds for the
         * ENCODER_SYNC follower motor. When not called, the follower inherits the
         * lead thresholds. Only meaningful on mechanisms with an ENCODER_SYNC follower.
         *
         * @param lowerCurrentAmps minimum detection current (amps) for lower-limit stall
         * @param lowerMaxSpeedRps maximum |velocity| (RPS) for lower-limit stall
         * @param upperCurrentAmps minimum detection current (amps) for upper-limit stall
         * @param upperMaxSpeedRps maximum |velocity| (RPS) for upper-limit stall
         */
        public Builder withFollowerTravelLimits(double lowerCurrentAmps, double lowerMaxSpeedRps,
                                                double upperCurrentAmps, double upperMaxSpeedRps) {
            this.followerLowerCurrentAmps = lowerCurrentAmps;
            this.followerLowerMaxSpeedRps = lowerMaxSpeedRps;
            this.followerUpperCurrentAmps = upperCurrentAmps;
            this.followerUpperMaxSpeedRps = upperMaxSpeedRps;
            return this;
        }

        /**
         * Set how many consecutive loops the stall condition must hold before a
         * travel limit latches. Default: 3 (~60ms at 50Hz).
         * Increase to reduce false positives from current transients.
         */
        public Builder withStallDetectionCycles(int cycles) {
            if (cycles < 1)
                throw new IllegalArgumentException(
                    "MechanismConfig '" + name + "': stallDetectionCycles must be >= 1");
            this.stallDetectionCycles = cycles;
            return this;
        }

        /**
         * Set the encoder value (degrees, mechanism shaft) written to both lead and
         * follower after homing completes. Default: Double.NaN, which writes 0 degrees.
         */
        public Builder withHomingZeroOffset(double offsetDeg) {
            this.homingZeroOffsetDeg = offsetDeg;
            return this;
        }

        /**
         * Declare the motor each ThriftyBot Nova drives. Required on THRIFTYBOT_NOVA
         * mechanisms: the Nova is constructed for this motor, and ConfigVerifier flags
         * a mismatch on readback. A wrong motor type (NEO vs Minion) is a known
         * silent-failure mode. Defaults to null (other vendors).
         *
         * @param type MotorIOConfig.NovaMotorType.NEO, MINION, PULSAR, or BRUSHED
         */
        public Builder withNovaMotorType(MotorIOConfig.NovaMotorType type) {
            this.novaMotorType = type;
            return this;
        }

        /** SystemCore CAN port all of this mechanism's motors are wired to. Default CAN_S0. */
        public Builder withCanPort(CANPort port) {
            this.canPort = port;
            return this;
        }

        /**
         * CAN status signal rates (CTRE only). Defaults: 250 Hz, 4 Hz temps,
         * no bus optimization.
         *
         * @param updateHz         velocity / position / current / voltage signals
         * @param tempUpdateHz     temperature signal
         * @param optimizeCanUsage true = silence un-registered signals (flip only
         *                         after the mechanism is validated on the robot)
         */
        public Builder withCanSignals(double updateHz, double tempUpdateHz, boolean optimizeCanUsage) {
            this.signalUpdateHz         = updateHz;
            this.tempSignalUpdateHz     = tempUpdateHz;
            this.optimizeCanUtilization = optimizeCanUsage;
            return this;
        }

        /** Build and return the immutable MechanismConfig. */
        public MechanismConfig build() {
            return new MechanismConfig(this);
        }
    }
}
