package frc.lib.util;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;

/**
 * Startup motor config verification registry.
 *
 * <h2>Usage</h2>
 *
 * <p>At robot startup, after constructing all subsystems and before enabling:
 *
 * <pre>{@code
 * // Swerve — one call per module
 * ConfigVerifier.register(frontLeftModule);
 * ConfigVerifier.register(frontRightModule);
 * ConfigVerifier.register(backLeftModule);
 * ConfigVerifier.register(backRightModule);
 *
 * // Mechanisms — same interface
 * ConfigVerifier.register(myShooter);
 * ConfigVerifier.register(myElevator);
 *
 * ConfigVerifier.runAll();
 * }</pre>
 *
 * <h2>What it checks</h2>
 *
 * <p>Each registered device retries its config apply up to 5× with a 50ms delay,
 * then reads the config back from the device and diffs key fields:
 *
 * <ul>
 *   <li><b>CTRE TalonFX</b>: inversion, neutralMode, supplyCurrentLimit, statorCurrentLimit</li>
 *   <li><b>REV Spark</b>: inversion, idleMode, smartCurrentLimit</li>
 *   <li>{@code ThriftyNova}: inversion, brakeMode, motorType (if withNovaMotorType() was set)</li>
 * </ul>
 *
 * <h2>Fault surface</h2>
 *
 * <ul>
 *   <li>Dashboard key {@code "ConfigVerifier/Status"} — "OK", or the number of faults detected</li>
 *   <li>Dashboard key {@code "ConfigVerifier/Faults"} — fault details, one device after another</li>
 *   <li>Driver Station console — DriverStationErrors.reportError() for any failure</li>
 * </ul>
 *
 * <p>A per-device pass/fail is also pushed under "ConfigVerifier/&lt;DeviceName>".
 *
 * <h2>Simulation</h2>
 *
 * <p>Skipped in simulation: no physical controllers answer, so every apply/readback
 * would time out and flood the console. Status reads "SKIPPED (simulation)".
 */
public final class ConfigVerifier {

    private static final List<IConfigVerifiable> registry = new ArrayList<>();

    private ConfigVerifier() {}

    /**
     * Register a device or mechanism group for startup verification.
     * Call once per device after construction, before runAll().
     *
     * @param device any IConfigVerifiable — SwerveModule, MechanismUnit subclass,
     *               ShooterMechanism, ElevatorMechanism, etc.
     */
    public static void register(IConfigVerifiable device) {
        registry.add(device);
    }

    /**
     * Run verification for all registered devices and surface results.
     * Call once at robot startup, after all register() calls.
     * Blocks for up to (5 retries × 50ms × device count) — typically &lt; 2s total.
     */
    public static void runAll() {
        if (RobotBase.isSimulation()) {
            Dashboard.log("ConfigVerifier/Status", "SKIPPED (simulation)");
            Dashboard.log("ConfigVerifier/Faults", "");
            System.out.println("[ConfigVerifier] Skipped in simulation ("
                               + registry.size() + " device group(s) registered).");
            return;
        }
        verify(registry);
    }

    /**
     * Verifies the given devices and publishes the results. Separate from {@link #runAll()},
     * which skips simulation, so tests can run it on fakes.
     *
     * @param devices devices to verify, each asked exactly once
     */
    static void verify(List<IConfigVerifiable> devices) {
        if (devices.isEmpty()) {
            Dashboard.log("ConfigVerifier/Status", "OK (no devices registered)");
            Dashboard.log("ConfigVerifier/Faults", "");
            return;
        }

        List<ConfigVerifyResult> allResults = new ArrayList<>();
        for (IConfigVerifiable device : devices) {
            allResults.addAll(device.verifyConfig());
        }

        // Publish per-device pass/fail
        for (ConfigVerifyResult r : allResults) {
            Dashboard.log(
                "ConfigVerifier/" + r.deviceName,
                r.passed() ? "OK" : "FAIL");
        }

        // Aggregate failures
        List<ConfigVerifyResult> failures = new ArrayList<>();
        for (ConfigVerifyResult r : allResults) {
            if (!r.passed()) failures.add(r);
        }

        if (failures.isEmpty()) {
            Dashboard.log("ConfigVerifier/Status", "OK");
            Dashboard.log("ConfigVerifier/Faults", "");
            System.out.println("[ConfigVerifier] All " + allResults.size()
                               + " motor controller(s) verified OK.");
            return;
        }

        // Build fault string
        StringBuilder faultStr = new StringBuilder();
        for (ConfigVerifyResult r : failures) {
            if (faultStr.length() > 0) faultStr.append("\n");
            faultStr.append(r.toString());
        }

        Dashboard.log("ConfigVerifier/Status",
            failures.size() + " FAULT(S) DETECTED — CHECK DRIVER STATION");
        Dashboard.log("ConfigVerifier/Faults", faultStr.toString());

        // DS console — loud and visible before enabling
        DriverStationErrors.reportError(
            "[ConfigVerifier] *** MOTOR CONFIG FAULT(S) — "
            + failures.size() + " of " + allResults.size() + " device(s) failed ***\n"
            + faultStr,
            false);
    }
}
