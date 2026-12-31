package frc.lib.testing;

import org.junit.jupiter.api.extension.BeforeAllCallback;
import org.junit.jupiter.api.extension.ExtensionContext;

import edu.wpi.first.hal.HAL;

/**
 * Starts the WPILib HAL in simulation before a test class runs.
 *
 * <p>Any test that builds a WPILib object backed by the HAL (motors, analog inputs, sim
 * devices, the command scheduler) needs this. Pure-math tests don't.
 *
 * <p>The HAL is started once per test JVM, however many classes use this extension.
 *
 * <h2>Usage</h2>
 *
 * <pre>{@code
 * @ExtendWith(HalExtension.class)
 * class SwerveModuleTest { ... }
 * }</pre>
 */
public final class HalExtension implements BeforeAllCallback {

    private static boolean initialized = false;

    @Override
    public void beforeAll(ExtensionContext context) {
        initialize();
    }

    /** Starts the HAL if it isn't running yet. Safe to call more than once. */
    public static synchronized void initialize() {
        if (initialized) return;
        if (!HAL.initialize(500, 0)) {
            throw new IllegalStateException("HAL.initialize() failed: WPILib sim natives not loaded");
        }
        initialized = true;
    }
}
