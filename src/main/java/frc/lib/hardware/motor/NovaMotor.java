package frc.lib.hardware.motor;

import com.thrifty.core.Motor.Direction;
import com.thrifty.core.Motor.MotorType;
import com.thrifty.core.Motor.Slot;
import com.thrifty.core.ThriftyStatusCode;
import com.thrifty.nova.Nova;
import com.thrifty.nova.NovaConfig;
import com.thrifty.nova.NovaControl;
import com.thrifty.nova.NovaStatusView;

import org.wpilib.driverstation.DriverStationErrors;

import java.util.ArrayList;
import java.util.List;

import frc.lib.util.ConfigVerifyResult;

/// IMotorIO for the ThriftyBot Nova controller (NEO, Minion, Pulsar, brushed),
/// on the ThriftyLib 2027 API (`com.thrifty.nova.Nova`).
///
/// ## Gear ratio — manual scaling
///
/// The Nova's `sensorToMechanismRatio` is pinned to 1.0: its status readings
/// stay in raw motor rotations either way, and how the ratio scales targets
/// and soft limits depends on the Nova firmware version. So, as before,
/// setpoints and soft limits are multiplied by gearRatio before being sent and
/// feedback is divided by gearRatio on readback, and PID gains act on motor
/// rotations.
///
/// ## Feed-forward
///
/// kS maps to the slot 0 `f` term. kV/kA are not configurable on-controller.
/// Rio-computed FF is sent as volts with each request
/// (`withFeedForward(ffVolts)`), the unit ThriftyLib 2026 used.
///
/// ## Motion profile
///
/// The Nova's onboard motion profile is not used yet — hasHardwareMotionProfile()
/// is false, so MechanismUnit applies its software setpoint step-limiter instead.
///
/// ## Continuous wrap
///
/// No hardware wrap on the internal encoder — setPosition() computes the
/// shortest path in software.
///
/// ## Followers
///
/// follow() mirrors the leader's output. Inverted follow is not supported in
/// software (use physical mounting). ENCODER_SYNC is not supported — independent
/// encoder readback on a following Nova is not reliable.
///
/// ## Simulation
///
/// ThriftyLib 2027 simulates the Nova itself; simulationPeriodic() advances it.
///
/// ## Motor type
///
/// The Nova is constructed for a specific motor, so withNovaMotorType() is
/// required — running the wrong motor profile is a known silent-failure mode.
public class NovaMotor implements IMotorIO {

    private static final String VENDOR = MotorVendor.THRIFTYBOT_NOVA.displayName;

    private final MotorIOConfig config;
    private final Nova          motor;
    private final double        gearRatio;

    // Live gains — updated by applyGains() so verifyConfig() re-applies tuned values
    private double kP, kI, kD, kS;

    // Follow target and active slot — kept so verifyConfig() / requests re-apply them
    private int  followCanId = -1;
    private Slot pidSlot     = Slot.SLOT0;

    public NovaMotor(MotorIOConfig config) {
        if (config.vendor != MotorVendor.THRIFTYBOT_NOVA)
            throw new IllegalArgumentException("NovaMotor: vendor must be THRIFTYBOT_NOVA, got " + config.vendor);
        if (config.novaMotorType == null)
            throw new IllegalArgumentException("NovaMotor CAN " + config.canId
                + ": withNovaMotorType() is required — the Nova is constructed for a specific motor");
        this.config    = config;
        this.gearRatio = config.gearRatio;
        kP = config.kP; kI = config.kI; kD = config.kD; kS = config.kS;

        motor = new Nova(config.canPort.value, config.canId, toNovaType(config.novaMotorType));
        applyConfiguration();
    }

    /// The complete Nova configuration — used at construction and by verifyConfig().
    private ThriftyStatusCode applyConfiguration() {
        List<NovaConfig.Config> cfg = new ArrayList<>();
        cfg.add(NovaConfig.direction(toDirection(config.inverted)));
        cfg.add(NovaConfig.brakeMode(config.brakeOnNeutral));
        cfg.add(NovaConfig.supplyCurrent(config.supplyCurrentLimitAmps));
        cfg.add(NovaConfig.sensorToMechanismRatio(1.0));
        cfg.add(NovaConfig.pid0(kP, kI, kD, kS, 0.0, 0.0));
        cfg.add(NovaConfig.useSlot(pidSlot));

        boolean hasFwd = !Double.isNaN(config.softLimitForwardRot);
        boolean hasRev = !Double.isNaN(config.softLimitReverseRot);
        if (hasFwd) cfg.add(NovaConfig.softLimitForward(config.softLimitForwardRot * gearRatio));
        if (hasRev) cfg.add(NovaConfig.softLimitReverse(config.softLimitReverseRot * gearRatio));
        cfg.add(NovaConfig.softLimitEnable(hasFwd || hasRev));

        if (config.openLoopRampSecs > 0.0) {
            cfg.add(NovaConfig.rampForward(config.openLoopRampSecs));
            cfg.add(NovaConfig.rampReverse(config.openLoopRampSecs));
        }
        if (followCanId >= 0) cfg.add(NovaConfig.follow(followCanId));

        return motor.configure(cfg.toArray(NovaConfig.Config[]::new));
    }

    // ─────────────────────────────────────────────────────────────────────────
    // IMotorIO — commands
    // ─────────────────────────────────────────────────────────────────────────

    @Override
    public MotorIOConfig getConfig() { return config; }

    @Override
    public void setDutyCycle(double duty) {
        motor.control(NovaControl.percent(duty));
    }

    @Override
    public void setVelocity(double velocityRps, double ffVolts) {
        motor.control(NovaControl.velocity(velocityRps * gearRatio)
            .withSlot(pidSlot).withFeedForward(ffVolts));
    }

    @Override
    public void setPosition(double positionRot, double ffVolts) {
        double targetRot = config.continuousWrap ? shortestPathTarget(positionRot) : positionRot;
        motor.control(NovaControl.position(targetRot * gearRatio)
            .withSlot(pidSlot).withFeedForward(ffVolts));
    }

    /**
     * Software continuous wrap: returns the continuous mechanism position that
     * reaches {@code wrappedTargetRot} (in [-0.5, 0.5)) by the shortest path.
     */
    private double shortestPathTarget(double wrappedTargetRot) {
        double mechPos = getPositionRot();
        // Where is the current position within one full rotation? → [-0.5, 0.5)
        double mechMod = mechPos - Math.floor(mechPos);
        if (mechMod >= 0.5) mechMod -= 1.0;
        double delta = wrappedTargetRot - mechMod;
        if (delta >  0.5) delta -= 1.0;
        if (delta < -0.5) delta += 1.0;
        return mechPos + delta;
    }

    @Override
    public void stop() {
        motor.stop();
    }

    @Override
    public void follow(IMotorIO leader, boolean opposeLeader) {
        if (opposeLeader) {
            DriverStationErrors.reportWarning("[NovaMotor] CAN " + config.canId
                + ": inverted follow requested, but Nova's follow() API does not support "
                + "inversion in software. Use physical motor mounting instead.", false);
        }
        followCanId = leader.getConfig().canId;
        motor.configure(NovaConfig.follow(followCanId));
    }

    @Override
    public void setEncoderPosition(double positionRot) {
        // ThriftyLib 2027 takes rotations here (2026 took raw encoder ticks)
        motor.setPosition(positionRot * gearRatio);
    }

    @Override
    public void applyGains(double kP, double kI, double kD, double kS, double kV, double kA) {
        // kV/kA not configurable on-controller
        this.kP = kP; this.kI = kI; this.kD = kD; this.kS = kS;
        motor.configure(NovaConfig.pid0(kP, kI, kD, kS, 0.0, 0.0));
    }

    @Override
    public void simulationPeriodic() {
        motor.simulationPeriodic();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // IMotorIO — feedback
    // ─────────────────────────────────────────────────────────────────────────

    private NovaStatusView status() { return motor.status(); }

    @Override public double getPositionRot()        { return status().getPosition() / gearRatio; }
    @Override public double getVelocityRps()        { return status().getVelocity() / gearRatio; }
    @Override public double getSupplyCurrentAmps()  { return status().getCurrentSupply(); }
    @Override public double getStatorCurrentAmps()  { return status().getCurrentStator(); }
    @Override public double getMotorVoltage()       { return status().getAppliedVoltage(); }
    @Override public double getTemperatureC()       { return status().getTemperature(); }

    // The Nova reports limit-switch inputs, not soft-limit state — compare against the limits
    @Override
    public boolean isForwardSoftLimitHit() {
        return !Double.isNaN(config.softLimitForwardRot) && getPositionRot() >= config.softLimitForwardRot;
    }

    @Override
    public boolean isReverseSoftLimitHit() {
        return !Double.isNaN(config.softLimitReverseRot) && getPositionRot() <= config.softLimitReverseRot;
    }

    @Override
    public double getStallDetectionCurrentAmps() { return status().getCurrentStator(); }

    @Override public boolean hasHardwareMotionProfile() { return false; }
    @Override public boolean supportsEncoderSync()      { return false; }

    // ─────────────────────────────────────────────────────────────────────────
    // Nova-only extras — reach by casting IMotorIO to NovaMotor
    // ─────────────────────────────────────────────────────────────────────────

    /** Switch the active PID slot (SLOT0 is configured from MotorIOConfig). */
    public void usePIDSlot(Slot slot) {
        pidSlot = slot;
        motor.configure(NovaConfig.useSlot(slot));
    }

    /** Configure the alternate PID slot (slot 1). ff = the slot's {@code f} term. */
    public void configureAlternatePIDSlot(double p, double i, double d, double ff) {
        motor.configure(NovaConfig.pid1(p, i, d, ff, 0.0, 0.0));
    }

    /** Direct access to the Nova. Advanced use only — prefer the IMotorIO API. */
    public Nova getNova() {
        return motor;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Startup verification
    // ─────────────────────────────────────────────────────────────────────────

    @Override
    public ConfigVerifyResult verifyConfig(String label) {
        boolean applyOk = false;
        for (int attempt = 0; attempt < VERIFY_RETRIES; attempt++) {
            if (applyConfiguration().isOk()) { applyOk = true; break; }
            try { Thread.sleep(VERIFY_DELAY_MS); } catch (InterruptedException ignored) {}
        }
        if (!applyOk) return new ConfigVerifyResult(label, config.canId, VENDOR, false, List.of());

        // Give the status frames a moment to reflect the new configuration
        try { Thread.sleep(VERIFY_DELAY_MS); } catch (InterruptedException ignored) {}
        NovaStatusView s = status();
        s.refresh();

        List<String> mismatches = new ArrayList<>();
        Direction wantDir = toDirection(config.inverted);
        if (s.getDirection() != wantDir)
            mismatches.add("direction: expected " + wantDir + " got " + s.getDirection());
        if (s.getBrakeMode() != config.brakeOnNeutral)
            mismatches.add("brakeMode: expected " + config.brakeOnNeutral + " got " + s.getBrakeMode());
        MotorType wantType = toNovaType(config.novaMotorType);
        if (s.getMotorType() != wantType)
            mismatches.add("motorType: expected " + wantType + " got " + s.getMotorType()
                           + " — wrong motor type is a known silent-failure mode");

        return new ConfigVerifyResult(label, config.canId, VENDOR, true, mismatches);
    }

    private static MotorType toNovaType(MotorIOConfig.NovaMotorType type) {
        return MotorType.valueOf(type.name());
    }

    /// ThriftyLib's mapping: non-inverted is CLOCKWISE for positive output (viewed into the shaft).
    private static Direction toDirection(boolean inverted) {
        return Direction.fromInverted(inverted);
    }
}
