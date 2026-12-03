package frc.lib.control;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.datalog.*;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.DriverStationErrors;
import frc.lib.util.Dashboard;

import frc.lib.hardware.motor.IMotorIO;
import frc.lib.util.IConfigVerifiable;
import frc.lib.util.ConfigVerifyResult;

/**
 * One mechanism's motor group (leader + optional followers) with all shared
 * control logic. Built on IMotorIO, so it contains no vendor code — the vendor
 * for every motor comes from the MechanismConfig.
 *
 * <p>Instantiate via factory:
 *
 * <pre>{@code
 * MechanismUnit arm = MechanismUnit.create(config);
 * }</pre>
 *
 * <p>Or with pre-built IMotorIOs (unit tests use FakeMotorIO this way):
 *
 * <pre>{@code
 * MechanismUnit arm = new MechanismUnit(config, leaderIO, followerIO);
 * }</pre>
 *
 * <p>Vendor-only features (CTRE torque control, Nova PID slot 1, ...) are reached
 * by casting getLeader() to CTREMotor / REVMotor / NovaMotor.
 *
 * <h2>Shared logic in this class</h2>
 *
 * <ul>
 *   <li>Follower topology wiring (MECHANICAL hardware follow, ENCODER_SYNC)</li>
 *   <li>Tier-2 + Tier-3 FF computation (lambda calls + sum)</li>
 *   <li>Finite-difference acceleration estimation (dv/dt)</li>
 *   <li>Software duty cycle ramp (fallback when hardware ramp unavailable)</li>
 *   <li>Software motion-profile step limiter (controllers without MotionMagic/MAXMotion)</li>
 *   <li>PID live-tuning loop (dashboard read-back → IMotorIO.applyGains)</li>
 *   <li>ENCODER_SYNC follower correction (position error → duty cycle output)</li>
 *   <li>Current-based end-of-travel detection and homing</li>
 *   <li>DataLog entry lifecycle (per-instance, not static)</li>
 *   <li>dashboard telemetry publishing</li>
 * </ul>
 *
 * <h2>Call pattern in subsystem periodic</h2>
 *
 * <pre>{@code
 * // One call per loop — encoder sync, FF, PID tuning, and telemetry are automatic:
 * arm.setPosition(targetDeg);
 * }</pre>
 *
 * <h2>Thread safety</h2>
 *
 * <p>All methods are intended to be called from the WPILib robot periodic thread
 * (CommandScheduler.run() context). No synchronization is performed.
 * The tier-2/3 FF lambdas and all state fields assume single-threaded access.
 */
public class MechanismUnit implements IConfigVerifiable {

    // ── Homing direction (public — used in startHoming() calls) ───────────────

    /**
     * Direction to drive during a homing operation.
     * POSITIVE = positive duty cycle (increasing position reading).
     * NEGATIVE = negative duty cycle (decreasing position reading).
     * Physical direction depends on the leader motor's inversion config.
     */
    public enum HomingDirection { POSITIVE, NEGATIVE }

    /** Homing state machine states (private — implementation detail). */
    private enum HomingState { IDLE, IN_PROGRESS, COMPLETE }

    // ── Config + hardware ─────────────────────────────────────────────────────
    protected final MechanismConfig config;
    private   final IMotorIO         leader;
    /** followers[i] drives canIds[i + 1]. */
    private   final IMotorIO[]       followers;

    // ── Live PID gains (read back from the dashboard each loop) ─────────────
    protected double kP, kI, kD, kS, kV, kA;

    // ── Setpoint tracking (for isAtSetpoint) ─────────────────────────────────
    private double  lastSetpoint              = 0.0;
    private boolean lastSetpointIsVelocity    = false;
    private boolean atSetpointWarningLogged   = false;

    // ── Acceleration estimation (finite difference) ───────────────────────────
    private double prevVelocityRps = 0.0;
    private double accelRpss       = 0.0;

    // ── Software duty cycle ramp state ────────────────────────────────────────
    private double rampedDutyCycle = 0.0;

    // ── Software motion-profile state ─────────────────────────────────────────
    private final boolean softwareMotionProfile;
    private double  rampedVelocitySetpoint  = 0.0;
    private double  rampedPositionSetpoint  = 0.0;
    private boolean positionInitialized     = false;

    // ── Cached ENCODER_SYNC follower index ────────────────────────────────────
    // 1-based index into config.canIds[]. -1 when no ENCODER_SYNC follower exists.
    // Computed once at construction; avoids scanning followerModes[] every cycle.
    private final int encoderSyncFollowerIndex;

    // ── Travel limit latch state ──────────────────────────────────────────────
    // Each stall counter tracks consecutive loops where both current and speed
    // thresholds are met. When counter >= stallDetectionCycles, the latch sets.
    private int     leadLowerStallCount      = 0;
    private int     leadUpperStallCount      = 0;
    private int     followerLowerStallCount  = 0;
    private int     followerUpperStallCount  = 0;

    private boolean leadLowerLimitLatched      = false;
    private boolean leadUpperLimitLatched      = false;
    private boolean followerLowerLimitLatched  = false;
    private boolean followerUpperLimitLatched  = false;

    // ── Homing state machine ──────────────────────────────────────────────────
    private HomingState     homingState               = HomingState.IDLE;
    private HomingDirection homingDirection           = HomingDirection.NEGATIVE;
    private double          homingDutyCycle           = 0.0;
    private double          homingLeadCurrentAmps     = 0.0;
    private double          homingLeadSpeedRps        = 0.0;
    private double          homingFollowerCurrentAmps = 0.0;
    private double          homingFollowerSpeedRps    = 0.0;
    private int             homingLeadStallCount      = 0;
    private int             homingFollowerStallCount  = 0;
    private boolean         leadHomed                 = false;
    private boolean         followerHomed             = false;

    // ── Dashboard tunables (under [Name]/PID/) ────────────────────────────────
    // Package-private so tests can stand in for a dashboard edit.
    Dashboard.TunableNumber kPTunable, kITunable, kDTunable, kSTunable, kVTunable, kATunable;

    // ── Dashboard key prefixes ────────────────────────────────────────────────
    protected final String dashPrefix;   // "[Name]/"
    private   final String pidPrefix;    // "[Name]/PID/"

    // ── DataLog entries (per-instance) ────────────────────────────────────────
    private DoubleLogEntry  logCommandedVelocityRps;
    private DoubleLogEntry  logActualVelocityRps;
    private DoubleLogEntry  logCommandedPositionDeg;
    private DoubleLogEntry  logActualPositionDeg;
    private DoubleLogEntry  logDutyCycle;
    private DoubleLogEntry  logAppliedFFVolts;
    private DoubleLogEntry  logSupplyCurrentA;
    private DoubleLogEntry  logStatorCurrentA;
    private DoubleLogEntry  logMotorVoltageV;
    private DoubleLogEntry  logTempC;
    private BooleanLogEntry logForwardLimit;
    private BooleanLogEntry logReverseLimit;
    // ENCODER_SYNC only (null otherwise):
    private DoubleLogEntry  logSyncErrorRot;
    private DoubleLogEntry  logSyncOutput;
    // Travel limits (null when limits not configured):
    private BooleanLogEntry logLeadLowerLimit;
    private BooleanLogEntry logLeadUpperLimit;
    private BooleanLogEntry logFollowerLowerLimit;
    private BooleanLogEntry logFollowerUpperLimit;
    // Homing (always allocated):
    private BooleanLogEntry logIsHoming;

    // ─────────────────────────────────────────────────────────────────────────
    // Static factory
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Create a MechanismUnit for the given config, constructing one IMotorIO per
     * CAN ID with the vendor named in the config.
     */
    public static MechanismUnit create(MechanismConfig config) {
        IMotorIO   leader    = IMotorIO.create(config.motorConfig(0));
        IMotorIO[] followers = new IMotorIO[config.canIds.length - 1];
        for (int i = 0; i < followers.length; i++) {
            followers[i] = IMotorIO.create(config.motorConfig(i + 1));
        }
        return new MechanismUnit(config, leader, followers);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Constructor
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * @param config    mechanism config
     * @param leader    IMotorIO for canIds[0]
     * @param followers IMotorIOs for canIds[1..n], in order
     * @throws IllegalArgumentException if the follower count does not match the
     *         config, or an ENCODER_SYNC follower uses a controller that cannot sync
     */
    public MechanismUnit(MechanismConfig config, IMotorIO leader, IMotorIO... followers) {
        if (followers.length != config.canIds.length - 1)
            throw new IllegalArgumentException(
                "MechanismUnit '" + config.name + "': expected " + (config.canIds.length - 1)
                + " follower IMotorIOs, got " + followers.length);

        this.config     = config;
        this.leader     = leader;
        this.followers  = followers;
        this.dashPrefix = config.name + "/";
        this.pidPrefix  = config.name + "/PID/";

        kP = config.pid[0];
        kI = config.pid[1];
        kD = config.pid[2];
        kS = config.pid[3];
        kV = config.pid[4];
        kA = config.pid[5];

        softwareMotionProfile = config.motionCruiseVelocityRps > 0.0 && !leader.hasHardwareMotionProfile();

        // Cache the ENCODER_SYNC follower index once — avoids a per-cycle array scan.
        // Must be set before initLogEntries(), which uses it to allocate log entries.
        int syncIdx = -1;
        for (int i = 1; i < config.canIds.length; i++) {
            if (config.followModeOf(i) == MotorConstants.FollowMode.ENCODER_SYNC) {
                syncIdx = i;
                break;
            }
        }
        this.encoderSyncFollowerIndex = syncIdx;

        configureFollowers();
        initLogEntries();
        publishPIDToDashboard();

        if (config.setpointDeadband <= 0.0) {
            DriverStationErrors.reportWarning(
                "[MechanismUnit] '" + config.name + "': setpointDeadband is not configured. "
                + "isAtSetpoint() will always return false. "
                + "Call withSetpointDeadband() in the MechanismConfig.Builder to enable it.", false);
        }
    }

    /**
     * Wire MECHANICAL followers to their designated leader in hardware and
     * reject ENCODER_SYNC on controllers that cannot support it.
     */
    private void configureFollowers() {
        for (int i = 1; i < config.canIds.length; i++) {
            MotorConstants.FollowMode mode = config.followModeOf(i);
            if (mode == MotorConstants.FollowMode.MECHANICAL) {
                // Follows the designated leader (may be another follower)
                followers[i - 1].follow(motorAt(config.followerLeaderIndexOf(i)),
                                        config.isFollowerInverted(i));
            } else if (mode == MotorConstants.FollowMode.ENCODER_SYNC
                       && !followers[i - 1].supportsEncoderSync()) {
                throw new IllegalArgumentException(
                    "MechanismUnit '" + config.name + "': ENCODER_SYNC follow mode is not supported by "
                    + followers[i - 1].getConfig() + " (motor index " + i + "). Use MECHANICAL instead.");
            }
        }
    }

    /** IMotorIO for canIds[index] (0 = leader). */
    private IMotorIO motorAt(int index) {
        return index == 0 ? leader : followers[index - 1];
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — called by subsystem periodic()
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Command duty cycle output.
     * Runs encoder-sync correction, applies hardware or software ramp, then
     * logs telemetry — all automatically. No additional calls needed in periodic().
     *
     * @param duty -1.0 to 1.0
     */
    public final void setDutyCycle(double duty) {
        if (isHoming()) {
            DriverStationErrors.reportWarning("[MechanismUnit] '" + config.name
                + "': setDutyCycle() called while homing — command ignored.", false);
            return;
        }
        runEncoderSync();
        checkTravelLimits();
        duty = applyTravelLimitBlock(duty, Math.signum(duty));
        applyDashboardPIDUpdates();
        double ramped = leader.hasHardwareDutyCycleRamp() ? duty : applyDutyCycleRamp(duty);
        leader.setDutyCycle(ramped);
        logDutyCycle.append(ramped);
        logTelemetry();
        logTravelLimitState();
    }

    /**
     * Command velocity setpoint (mechanism shaft, rotations/second).
     * Runs encoder-sync correction, computes and injects tier-2 + tier-3 FF,
     * updates PID from the dashboard, and logs telemetry — all automatically.
     * No additional calls needed in periodic().
     *
     * @param velocityRps target velocity (rotations/second, mechanism shaft)
     */
    public final void setVelocity(double velocityRps) {
        if (isHoming()) {
            DriverStationErrors.reportWarning("[MechanismUnit] '" + config.name
                + "': setVelocity() called while homing — command ignored.", false);
            return;
        }
        runEncoderSync();
        checkTravelLimits();
        velocityRps = applyTravelLimitBlock(velocityRps, Math.signum(velocityRps));
        applyDashboardPIDUpdates();
        updateAcceleration();
        double ffVolts = computeTotalFF();
        double target  = softwareMotionProfile ? applyVelocityRamp(velocityRps) : velocityRps;
        leader.setVelocity(target, ffVolts);
        lastSetpoint           = velocityRps;
        lastSetpointIsVelocity = true;
        logCommandedVelocityRps.append(velocityRps);
        logAppliedFFVolts.append(ffVolts);
        logTelemetry();
        logTravelLimitState();
    }

    /**
     * Command position setpoint (mechanism shaft, degrees).
     * Runs encoder-sync correction, computes and injects tier-2 + tier-3 FF,
     * updates PID from the dashboard, and logs telemetry — all automatically.
     * No additional calls needed in periodic().
     *
     * @param positionDeg target position (degrees, mechanism shaft)
     */
    public final void setPosition(double positionDeg) {
        if (isHoming()) {
            DriverStationErrors.reportWarning("[MechanismUnit] '" + config.name
                + "': setPosition() called while homing — command ignored.", false);
            return;
        }
        runEncoderSync();
        checkTravelLimits();
        // Position blocking: substitute current position to hold in place when
        // commanded into a latched limit. Clear the opposite latch when moving away.
        double currentDeg = leader.getPositionRot() * 360.0;
        double direction  = Math.signum(positionDeg - currentDeg);
        if (direction > 0 && isUpperLimitReached()) {
            positionDeg = currentDeg;
        } else if (direction < 0 && isLowerLimitReached()) {
            positionDeg = currentDeg;
        } else if (direction > 0) {
            clearLowerLatches();
        } else if (direction < 0) {
            clearUpperLatches();
        }
        applyDashboardPIDUpdates();
        updateAcceleration();
        double ffVolts     = computeTotalFF();
        double positionRot = positionDeg / 360.0;
        double targetRot   = softwareMotionProfile ? applyPositionRamp(positionRot) : positionRot;
        leader.setPosition(targetRot, ffVolts);
        lastSetpoint           = positionDeg;
        lastSetpointIsVelocity = false;
        logCommandedPositionDeg.append(positionDeg);
        logAppliedFFVolts.append(ffVolts);
        logTelemetry();
        logTravelLimitState();
    }

    /**
     * Stop the motor and reset ramp state. Logs final telemetry.
     * After calling stop(), the next duty cycle ramp will start from zero.
     */
    public final void stop() {
        rampedDutyCycle          = 0.0;
        rampedVelocitySetpoint   = 0.0;
        positionInitialized      = false;
        leader.stop();
        logTelemetry();
    }

    /**
     * Log all telemetry for this mechanism to DataLog and the dashboard.
     * Called automatically by setDutyCycle(), setVelocity(), setPosition(),
     * and stop() — no need to call this from subsystem periodic() directly.
     * Available as public for any case where telemetry is needed without
     * issuing a new command (e.g. reading state during disabled mode).
     */
    public final void logTelemetry() {
        double vel = leader.getVelocityRps();
        double pos = leader.getPositionRot() * 360.0;

        logActualVelocityRps.append(vel);
        logActualPositionDeg.append(pos);
        logSupplyCurrentA.append(leader.getSupplyCurrentAmps());
        logStatorCurrentA.append(leader.getStatorCurrentAmps());
        logMotorVoltageV.append(leader.getMotorVoltage());
        logTempC.append(leader.getTemperatureC());
        logForwardLimit.append(leader.isForwardSoftLimitHit());
        logReverseLimit.append(leader.isReverseSoftLimitHit());

        Dashboard.log(dashPrefix + "Velocity_rps",    vel);
        Dashboard.log(dashPrefix + "Position_deg",    pos);
        Dashboard.log(dashPrefix + "SupplyCurrent_A", leader.getSupplyCurrentAmps());
        Dashboard.log(dashPrefix + "MotorVoltage_V",  leader.getMotorVoltage());
        Dashboard.log(dashPrefix + "FwdLimit",       leader.isForwardSoftLimitHit());
        Dashboard.log(dashPrefix + "RevLimit",       leader.isReverseSoftLimitHit());
    }

    /**
     * Run encoder-sync correction for all ENCODER_SYNC followers.
     * Called automatically at the start of every set*() command.
     * No-op when no followers use ENCODER_SYNC mode.
     */
    private void runEncoderSync() {
        for (int i = 1; i < config.canIds.length; i++) {
            if (config.followModeOf(i) != MotorConstants.FollowMode.ENCODER_SYNC) continue;

            double leaderPosRot   = motorAt(config.followerLeaderIndexOf(i)).getPositionRot();
            double followerPosRot = followers[i - 1].getPositionRot();
            double errorRot       = leaderPosRot - followerPosRot;

            if (logSyncErrorRot != null) logSyncErrorRot.append(errorRot);
            if (Math.abs(errorRot) > config.encoderSyncDeadbandRot) {
                double correction = config.encoderSyncKp * errorRot;
                correction = Math.max(-1.0, Math.min(1.0, correction));
                followers[i - 1].setDutyCycle(correction);
                if (logSyncOutput != null) logSyncOutput.append(correction);
            } else {
                if (logSyncOutput != null) logSyncOutput.append(0.0);
            }
        }
    }

    // ── Getters ───────────────────────────────────────────────────────────────

    /** Current mechanism shaft velocity (rotations/second, signed). */
    public final double getVelocityRps()    { return leader.getVelocityRps(); }

    /** Current mechanism shaft position (degrees). */
    public final double getPositionDeg()    { return leader.getPositionRot() * 360.0; }

    /** Supply (input) current in amps. */
    public final double getSupplyCurrent()  { return leader.getSupplyCurrentAmps(); }

    /** Stator (output) current in amps. 0 on REV (not exposed). */
    public final double getStatorCurrent()  { return leader.getStatorCurrentAmps(); }

    /** Motor terminal voltage in volts. */
    public final double getMotorVoltage()   { return leader.getMotorVoltage(); }

    /** True if the forward soft/hard limit is currently triggered. */
    public final boolean isForwardLimit()   { return leader.isForwardSoftLimitHit(); }

    /** True if the reverse soft/hard limit is currently triggered. */
    public final boolean isReverseLimit()   { return leader.isReverseSoftLimitHit(); }

    /**
     * Returns true when the mechanism is within its configured setpoint deadband.
     * Uses the most recently commanded setpoint from setVelocity() or setPosition().
     *
     * <p>Velocity mechanisms: compares actual RPS against the last setVelocity() value.
     * Position mechanisms: compares actual degrees against the last setPosition() value.
     *
     * <p>Always returns false if config.setpointDeadband was not set (default 0.0).
     * A warning is logged to the driver station the first time this is called
     * without a deadband configured — and once at construction time.
     */
    public final boolean isAtSetpoint() {
        if (config.setpointDeadband <= 0.0) {
            if (!atSetpointWarningLogged) {
                DriverStationErrors.reportWarning(
                    "[MechanismUnit] '" + config.name + "': isAtSetpoint() called but "
                    + "setpointDeadband is not configured — returning false. "
                    + "Call withSetpointDeadband() in the MechanismConfig.Builder.", false);
                atSetpointWarningLogged = true;
            }
            return false;
        }
        double actual = lastSetpointIsVelocity ? leader.getVelocityRps() : leader.getPositionRot() * 360.0;
        return Math.abs(actual - lastSetpoint) <= config.setpointDeadband;
    }

    /** The immutable config this unit was built from. */
    public final MechanismConfig getConfig() { return config; }

    /**
     * The leader IMotorIO. Cast to CTREMotor / REVMotor / NovaMotor for
     * vendor-only features. Prefer the MechanismUnit API where possible.
     */
    public final IMotorIO getLeader() { return leader; }

    /** Advance every motor's vendor simulation model. Call each loop in simulation. */
    public final void simulationPeriodic() {
        leader.simulationPeriodic();
        for (IMotorIO f : followers) f.simulationPeriodic();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Shared internal logic
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Sum tier-2 + tier-3 FF for the current cycle.
     * Both lambdas receive the same (position, velocity, acceleration) snapshot.
     */
    protected final double computeTotalFF() {
        double positionDeg = leader.getPositionRot() * 360.0;
        double velocityRps = leader.getVelocityRps();
        double t2 = config.tier2FF.compute(positionDeg, velocityRps, accelRpss);
        double t3 = config.tier3FF.compute(positionDeg, velocityRps, accelRpss);
        return t2 + t3;
    }

    /**
     * Update the finite-difference acceleration estimate.
     * Must be called once per cycle, before computeTotalFF().
     * Uses the previous velocity sample stored in prevVelocityRps.
     */
    private void updateAcceleration() {
        double currentVel = leader.getVelocityRps();
        accelRpss     = (currentVel - prevVelocityRps) / MotorConstants.LOOP_PERIOD_SECS;
        prevVelocityRps = currentVel;
    }

    /**
     * Software duty cycle ramp.
     * Steps rampedDutyCycle toward target by at most maxDelta per loop.
     * maxDelta = LOOP_PERIOD_SECS / openLoopRampSecs (full swing per second).
     * Returns target unchanged when openLoopRampSecs ≤ 0.
     */
    private double applyDutyCycleRamp(double target) {
        if (config.openLoopRampSecs <= 0.0) {
            rampedDutyCycle = target;
            return target;
        }
        double maxDelta = MotorConstants.LOOP_PERIOD_SECS / config.openLoopRampSecs;
        double delta    = target - rampedDutyCycle;
        delta           = Math.max(-maxDelta, Math.min(maxDelta, delta));
        rampedDutyCycle += delta;
        return rampedDutyCycle;
    }

    /**
     * Software velocity setpoint step-limiter, used when the leader has no
     * hardware motion profile. Steps rampedVelocitySetpoint toward target by at
     * most motionAccelerationRpss * LOOP_PERIOD_SECS per cycle.
     * Returns target unchanged when motionAccelerationRpss ≤ 0.
     */
    private double applyVelocityRamp(double targetRps) {
        if (config.motionAccelerationRpss <= 0.0) return targetRps;
        double maxDelta = config.motionAccelerationRpss * MotorConstants.LOOP_PERIOD_SECS;
        double delta    = targetRps - rampedVelocitySetpoint;
        delta           = Math.max(-maxDelta, Math.min(maxDelta, delta));
        rampedVelocitySetpoint += delta;
        return rampedVelocitySetpoint;
    }

    /**
     * Software position setpoint step-limiter, used when the leader has no
     * hardware motion profile. Seeds from current position on first call after
     * construction or stop().
     */
    private double applyPositionRamp(double targetRot) {
        if (config.motionAccelerationRpss <= 0.0) return targetRot;
        if (!positionInitialized) {
            rampedPositionSetpoint = leader.getPositionRot();
            positionInitialized    = true;
        }
        double maxDelta = config.motionAccelerationRpss * MotorConstants.LOOP_PERIOD_SECS;
        double delta    = targetRot - rampedPositionSetpoint;
        delta           = Math.max(-maxDelta, Math.min(maxDelta, delta));
        rampedPositionSetpoint += delta;
        return rampedPositionSetpoint;
    }

    /**
     * Read PID gains from the dashboard tunables and apply to controller if any changed.
     * Called at the start of every setDutyCycle/setVelocity/setPosition call.
     * Changes are only written to the controller when a value actually changes,
     * avoiding unnecessary CAN traffic.
     *
     * <p>NOTE: Live tuning via the dashboard is a development tool.
     * For REV controllers, applying new gains triggers a configure() call
     * which may briefly interrupt closed-loop control. Do not rely on this
     * at competition with time-critical mechanisms.
     */
    private void applyDashboardPIDUpdates() {
        double nkP = kPTunable.get();
        double nkI = kITunable.get();
        double nkD = kDTunable.get();
        double nkS = kSTunable.get();
        double nkV = kVTunable.get();
        double nkA = kATunable.get();
        if (nkP != kP || nkI != kI || nkD != kD || nkS != kS || nkV != kV || nkA != kA) {
            kP = nkP; kI = nkI; kD = nkD; kS = nkS; kV = nkV; kA = nkA;
            leader.applyGains(kP, kI, kD, kS, kV, kA);
        }
    }

    private void publishPIDToDashboard() {
        kPTunable = Dashboard.tunable(pidPrefix + "kP", kP);
        kITunable = Dashboard.tunable(pidPrefix + "kI", kI);
        kDTunable = Dashboard.tunable(pidPrefix + "kD", kD);
        kSTunable = Dashboard.tunable(pidPrefix + "kS", kS);
        kVTunable = Dashboard.tunable(pidPrefix + "kV", kV);
        kATunable = Dashboard.tunable(pidPrefix + "kA", kA);
    }

    private void initLogEntries() {
        DataLog log = DataLogManager.getLog();
        String p = "/" + config.name + "/";
        logCommandedVelocityRps = new DoubleLogEntry(log,  p + "CommandedVelocity_rps");
        logActualVelocityRps    = new DoubleLogEntry(log,  p + "ActualVelocity_rps");
        logCommandedPositionDeg = new DoubleLogEntry(log,  p + "CommandedPosition_deg");
        logActualPositionDeg    = new DoubleLogEntry(log,  p + "ActualPosition_deg");
        logDutyCycle            = new DoubleLogEntry(log,  p + "DutyCycle");
        logAppliedFFVolts       = new DoubleLogEntry(log,  p + "AppliedFF_volts");
        logSupplyCurrentA       = new DoubleLogEntry(log,  p + "SupplyCurrent_A");
        logStatorCurrentA       = new DoubleLogEntry(log,  p + "StatorCurrent_A");
        logMotorVoltageV        = new DoubleLogEntry(log,  p + "MotorVoltage_V");
        logTempC                = new DoubleLogEntry(log,  p + "Temp_C");
        logForwardLimit         = new BooleanLogEntry(log, p + "ForwardLimit");
        logReverseLimit         = new BooleanLogEntry(log, p + "ReverseLimit");
        // Allocate sync log entries if any follower uses ENCODER_SYNC
        if (encoderSyncFollowerIndex > 0) {
            logSyncErrorRot = new DoubleLogEntry(log, p + "EncoderSync/Error_rot");
            logSyncOutput   = new DoubleLogEntry(log, p + "EncoderSync/Output");
        }
        // Travel limit log entries — allocated only when limits are configured
        boolean hasTravelLimits = !Double.isNaN(config.leadLowerCurrentAmps)
                               || !Double.isNaN(config.leadUpperCurrentAmps);
        if (hasTravelLimits) {
            logLeadLowerLimit = new BooleanLogEntry(log, p + "TravelLimits/LeadLower");
            logLeadUpperLimit = new BooleanLogEntry(log, p + "TravelLimits/LeadUpper");
            if (encoderSyncFollowerIndex > 0) {
                logFollowerLowerLimit = new BooleanLogEntry(log, p + "TravelLimits/FollowerLower");
                logFollowerUpperLimit = new BooleanLogEntry(log, p + "TravelLimits/FollowerUpper");
            }
        }
        // Homing log entry — always allocated (homing is always available)
        logIsHoming = new BooleanLogEntry(log, p + "Homing/IsHoming");
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Travel limit detection — private helpers
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Update stall counters for lead and (if present) ENCODER_SYNC follower.
     * A limit latches when both detection current ≥ threshold AND
     * |velocity| ≤ threshold hold for stallDetectionCycles consecutive loops.
     * No-op when no travel limits are configured (early return).
     * Called at the start of every set*() invocation.
     */
    private void checkTravelLimits() {
        if (Double.isNaN(config.leadLowerCurrentAmps) && Double.isNaN(config.leadUpperCurrentAmps))
            return;

        double leadCurrent = leader.getStallDetectionCurrentAmps();
        double leadAbsVel  = Math.abs(leader.getVelocityRps());

        if (!Double.isNaN(config.leadLowerCurrentAmps) && !leadLowerLimitLatched) {
            if (leadCurrent >= config.leadLowerCurrentAmps && leadAbsVel <= config.leadLowerMaxSpeedRps) {
                if (++leadLowerStallCount >= config.stallDetectionCycles) leadLowerLimitLatched = true;
            } else {
                leadLowerStallCount = 0;
            }
        }
        if (!Double.isNaN(config.leadUpperCurrentAmps) && !leadUpperLimitLatched) {
            if (leadCurrent >= config.leadUpperCurrentAmps && leadAbsVel <= config.leadUpperMaxSpeedRps) {
                if (++leadUpperStallCount >= config.stallDetectionCycles) leadUpperLimitLatched = true;
            } else {
                leadUpperStallCount = 0;
            }
        }

        if (encoderSyncFollowerIndex < 0) return;

        // Resolve effective follower thresholds — NaN inherits the lead value
        double effLowerCurrent = Double.isNaN(config.followerLowerCurrentAmps) ? config.leadLowerCurrentAmps : config.followerLowerCurrentAmps;
        double effLowerSpeed   = Double.isNaN(config.followerLowerMaxSpeedRps)  ? config.leadLowerMaxSpeedRps  : config.followerLowerMaxSpeedRps;
        double effUpperCurrent = Double.isNaN(config.followerUpperCurrentAmps) ? config.leadUpperCurrentAmps : config.followerUpperCurrentAmps;
        double effUpperSpeed   = Double.isNaN(config.followerUpperMaxSpeedRps)  ? config.leadUpperMaxSpeedRps  : config.followerUpperMaxSpeedRps;

        IMotorIO syncFollower   = followers[encoderSyncFollowerIndex - 1];
        double followerCurrent = syncFollower.getStallDetectionCurrentAmps();
        double followerAbsVel  = Math.abs(syncFollower.getVelocityRps());

        if (!Double.isNaN(effLowerCurrent) && !followerLowerLimitLatched) {
            if (followerCurrent >= effLowerCurrent && followerAbsVel <= effLowerSpeed) {
                if (++followerLowerStallCount >= config.stallDetectionCycles) followerLowerLimitLatched = true;
            } else {
                followerLowerStallCount = 0;
            }
        }
        if (!Double.isNaN(effUpperCurrent) && !followerUpperLimitLatched) {
            if (followerCurrent >= effUpperCurrent && followerAbsVel <= effUpperSpeed) {
                if (++followerUpperStallCount >= config.stallDetectionCycles) followerUpperLimitLatched = true;
            } else {
                followerUpperStallCount = 0;
            }
        }
    }

    /** Clear lower-limit latches and reset their stall counters. */
    private void clearLowerLatches() {
        leadLowerLimitLatched     = false;
        leadLowerStallCount       = 0;
        followerLowerLimitLatched = false;
        followerLowerStallCount   = 0;
    }

    /** Clear upper-limit latches and reset their stall counters. */
    private void clearUpperLatches() {
        leadUpperLimitLatched     = false;
        leadUpperStallCount       = 0;
        followerUpperLimitLatched = false;
        followerUpperStallCount   = 0;
    }

    /**
     * Block a duty-cycle or velocity command in a latched direction.
     * Returns 0.0 when {@code direction} points into a latched limit.
     * Auto-clears the opposite latch when the command moves away from it.
     *
     * @param value     raw command value (duty cycle or velocity)
     * @param direction Math.signum of value (+1, -1, or 0)
     * @return the original value, or 0.0 if blocked
     */
    private double applyTravelLimitBlock(double value, double direction) {
        if (direction > 0 && isUpperLimitReached()) return 0.0;
        if (direction < 0 && isLowerLimitReached()) return 0.0;
        // Moving away from a limit: auto-clear the opposite latch
        if (direction > 0) clearLowerLatches();
        if (direction < 0) clearUpperLatches();
        return value;
    }

    /** Append travel limit latch state to DataLog and the dashboard. */
    private void logTravelLimitState() {
        if (logLeadLowerLimit != null) {
            logLeadLowerLimit.append(leadLowerLimitLatched);
            logLeadUpperLimit.append(leadUpperLimitLatched);
            Dashboard.log(dashPrefix + "TravelLimits/LeadLower", leadLowerLimitLatched);
            Dashboard.log(dashPrefix + "TravelLimits/LeadUpper", leadUpperLimitLatched);
            if (logFollowerLowerLimit != null) {
                logFollowerLowerLimit.append(followerLowerLimitLatched);
                logFollowerUpperLimit.append(followerUpperLimitLatched);
                Dashboard.log(dashPrefix + "TravelLimits/FollowerLower", followerLowerLimitLatched);
                Dashboard.log(dashPrefix + "TravelLimits/FollowerUpper", followerUpperLimitLatched);
            }
        }
        logIsHoming.append(isHoming());
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Travel limit state reporting — public API
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * True if the lower (reverse) travel limit is latched on either the lead or
     * the ENCODER_SYNC follower. Cleared automatically when a positive-direction
     * command is issued after the limit was reached.
     */
    public final boolean isLowerLimitReached() {
        return leadLowerLimitLatched || followerLowerLimitLatched;
    }

    /**
     * True if the upper (forward) travel limit is latched on either the lead or
     * the ENCODER_SYNC follower.
     */
    public final boolean isUpperLimitReached() {
        return leadUpperLimitLatched || followerUpperLimitLatched;
    }

    /** True if the lead motor's lower travel limit is currently latched. */
    public final boolean isLeadLowerLimitReached()     { return leadLowerLimitLatched; }

    /** True if the lead motor's upper travel limit is currently latched. */
    public final boolean isLeadUpperLimitReached()     { return leadUpperLimitLatched; }

    /**
     * True if the ENCODER_SYNC follower's lower travel limit is latched.
     * Always false on mechanisms without an ENCODER_SYNC follower.
     */
    public final boolean isFollowerLowerLimitReached() { return followerLowerLimitLatched; }

    /**
     * True if the ENCODER_SYNC follower's upper travel limit is latched.
     * Always false on mechanisms without an ENCODER_SYNC follower.
     */
    public final boolean isFollowerUpperLimitReached() { return followerUpperLimitLatched; }

    // ─────────────────────────────────────────────────────────────────────────
    // Homing — public API
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Begin homing with the same current/speed thresholds for both lead and follower.
     * Drives the mechanism in {@code dir} at {@code dutyCycle} magnitude until
     * stall is detected on each side independently.
     *
     * <p>Call {@link #updateHoming()} from the subsystem periodic every loop
     * while {@link #isHoming()} returns true. Do NOT call set*() while homing.</p>
     *
     * @param dir          direction to drive during homing
     * @param dutyCycle    magnitude of duty cycle to apply (will be sign-adjusted by dir)
     * @param minCurrentAmps minimum detection current (amps) for stall on both sides
     * @param maxSpeedRps  maximum |velocity| (RPS) for stall on both sides
     */
    public final void startHoming(HomingDirection dir, double dutyCycle,
                                  double minCurrentAmps, double maxSpeedRps) {
        startHoming(dir, dutyCycle, minCurrentAmps, maxSpeedRps, minCurrentAmps, maxSpeedRps);
    }

    /**
     * Begin homing with separate current/speed thresholds for lead and follower.
     * Useful when the two sides have different mechanical loads.
     *
     * @param dir                  direction to drive during homing
     * @param dutyCycle            magnitude of duty cycle (will be sign-adjusted by dir)
     * @param leadCurrentAmps      minimum detection current (amps) for lead-side stall
     * @param leadSpeedRps         maximum |velocity| (RPS) for lead-side stall
     * @param followerCurrentAmps  minimum detection current (amps) for follower-side stall
     * @param followerSpeedRps     maximum |velocity| (RPS) for follower-side stall
     */
    public final void startHoming(HomingDirection dir, double dutyCycle,
                                  double leadCurrentAmps, double leadSpeedRps,
                                  double followerCurrentAmps, double followerSpeedRps) {
        homingDirection           = dir;
        homingDutyCycle           = Math.abs(dutyCycle);
        homingLeadCurrentAmps     = leadCurrentAmps;
        homingLeadSpeedRps        = leadSpeedRps;
        homingFollowerCurrentAmps = followerCurrentAmps;
        homingFollowerSpeedRps    = followerSpeedRps;
        homingLeadStallCount      = 0;
        homingFollowerStallCount  = 0;
        leadHomed                 = false;
        // For mechanisms with no ENCODER_SYNC follower, consider follower vacuously homed
        followerHomed             = (encoderSyncFollowerIndex < 0);
        homingState               = HomingState.IN_PROGRESS;
    }

    /**
     * Advance the homing state machine. Must be called from the subsystem's
     * {@code periodic()} every loop while {@link #isHoming()} returns true.
     *
     * <p>Drives each side toward its hard stop, stops it when stall is confirmed,
     * and resets encoders once both sides complete. ENCODER_SYNC correction is
     * naturally suppressed (this method drives the follower directly and does
     * not call {@code runEncoderSync()}).</p>
     *
     * <p>Do NOT call setDutyCycle(), setVelocity(), or setPosition() while homing.</p>
     */
    public final void updateHoming() {
        if (homingState != HomingState.IN_PROGRESS) return;

        double leadDuty = (homingDirection == HomingDirection.POSITIVE)
            ? +homingDutyCycle : -homingDutyCycle;

        // ── Lead side ────────────────────────────────────────────────────────
        if (!leadHomed) {
            double leadCurrent = leader.getStallDetectionCurrentAmps();
            double leadAbsVel  = Math.abs(leader.getVelocityRps());
            boolean leadStalled = leadCurrent >= homingLeadCurrentAmps
                               && leadAbsVel  <= homingLeadSpeedRps;
            if (leadStalled) {
                if (++homingLeadStallCount >= config.stallDetectionCycles) {
                    leader.setDutyCycle(0.0);
                    leadHomed = true;
                }
            } else {
                homingLeadStallCount = 0;
                leader.setDutyCycle(leadDuty);
            }
        }

        // ── Follower side (ENCODER_SYNC only) ─────────────────────────────────
        if (encoderSyncFollowerIndex > 0 && !followerHomed) {
            IMotorIO syncFollower    = followers[encoderSyncFollowerIndex - 1];
            double followerCurrent  = syncFollower.getStallDetectionCurrentAmps();
            double followerAbsVel   = Math.abs(syncFollower.getVelocityRps());
            boolean followerStalled = followerCurrent >= homingFollowerCurrentAmps
                                   && followerAbsVel  <= homingFollowerSpeedRps;
            if (followerStalled) {
                if (++homingFollowerStallCount >= config.stallDetectionCycles) {
                    syncFollower.setDutyCycle(0.0);
                    followerHomed = true;
                }
            } else {
                homingFollowerStallCount = 0;
                // Drive follower in same mechanism direction.
                // The follower's own hardware inversion config handles physical direction;
                // no extra sign flip is needed here.
                syncFollower.setDutyCycle(leadDuty);
            }
        }

        // ── Completion check ──────────────────────────────────────────────────
        if (leadHomed && followerHomed) {
            double zeroRot = Double.isNaN(config.homingZeroOffsetDeg)
                ? 0.0 : config.homingZeroOffsetDeg / 360.0;
            leader.setEncoderPosition(zeroRot);
            if (encoderSyncFollowerIndex > 0) followers[encoderSyncFollowerIndex - 1].setEncoderPosition(zeroRot);
            homingState = HomingState.COMPLETE;
        }

        // ── Telemetry ─────────────────────────────────────────────────────────
        Dashboard.log(dashPrefix + "Homing/IsHoming",      isHoming());
        Dashboard.log(dashPrefix + "Homing/LeadHomed",     leadHomed);
        if (encoderSyncFollowerIndex > 0)
            Dashboard.log(dashPrefix + "Homing/FollowerHomed", followerHomed);
        logIsHoming.append(isHoming());
    }

    /**
     * Abort an in-progress homing operation. Both motors are stopped immediately.
     * Encoders are NOT reset. {@link #isHoming()} returns false after this call.
     */
    public final void cancelHoming() {
        if (homingState != HomingState.IN_PROGRESS) return;
        leader.setDutyCycle(0.0);
        if (encoderSyncFollowerIndex > 0)
            followers[encoderSyncFollowerIndex - 1].setDutyCycle(0.0);
        homingState   = HomingState.IDLE;
        leadHomed     = false;
        followerHomed = false;
    }

    /** True while a homing operation is in progress (started but not complete or cancelled). */
    public final boolean isHoming() { return homingState == HomingState.IN_PROGRESS; }

    /** True once homing has successfully completed and encoders have been reset. */
    public final boolean isHomingComplete() { return homingState == HomingState.COMPLETE; }

    /** True if the lead motor's side has finished homing. */
    public final boolean isLeadHomed() { return leadHomed; }

    /**
     * True if the ENCODER_SYNC follower's side has finished homing.
     * Always returns false when no ENCODER_SYNC follower is present
     * (use {@link #isHomingComplete()} as the canonical completion check).
     */
    public final boolean isFollowerHomed() {
        return encoderSyncFollowerIndex > 0 && followerHomed;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // IConfigVerifiable
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * Verify the leader and every ENCODER_SYNC follower. MECHANICAL followers
     * mirror the leader in hardware, so there is nothing independent to diff.
     * Called once by ConfigVerifier.runAll() at robot startup.
     */
    @Override
    public List<ConfigVerifyResult> verifyConfig() {
        List<ConfigVerifyResult> results = new ArrayList<>();
        results.add(leader.verifyConfig(config.name + " Leader"));
        for (int i = 1; i < config.canIds.length; i++) {
            if (config.followModeOf(i) == MotorConstants.FollowMode.ENCODER_SYNC) {
                results.add(followers[i - 1].verifyConfig(config.name + " Follower[" + i + "]"));
            }
        }
        return results;
    }
}
