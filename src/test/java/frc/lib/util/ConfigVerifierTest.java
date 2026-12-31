package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

import frc.lib.testing.DashboardCapture;
import frc.lib.testing.HalExtension;

/// ConfigVerifier: the startup check that every motor controller took its configuration. The
/// pit crew reads its dashboard keys before enabling, so a failed device must never read "OK".
@ExtendWith(HalExtension.class)
class ConfigVerifierTest {

    private DashboardCapture dash;

    @BeforeEach
    void captureDashboard() {
        dash = new DashboardCapture("ConfigVerifier");
    }

    /// A device group that returns fixed results and counts how often it is asked.
    private static final class FakeDevice implements IConfigVerifiable {
        final List<ConfigVerifyResult> results;
        int calls;

        FakeDevice(ConfigVerifyResult... results) {
            this.results = List.of(results);
        }

        @Override
        public List<ConfigVerifyResult> verifyConfig() {
            calls++;
            return results;
        }
    }

    private static ConfigVerifyResult pass(String name, int canId) {
        return new ConfigVerifyResult(name, canId, "Fake", true, List.of());
    }

    private static ConfigVerifyResult mismatch(String name, int canId, String... fields) {
        return new ConfigVerifyResult(name, canId, "Fake", true, List.of(fields));
    }

    private static ConfigVerifyResult applyFailed(String name, int canId) {
        return new ConfigVerifyResult(name, canId, "Fake", false, List.of());
    }

    private String status() { return dash.text("ConfigVerifier/Status"); }
    private String faults() { return dash.text("ConfigVerifier/Faults"); }

    // ── verify ────────────────────────────────────────────────────────────────

    @Test
    void everyDevicePassingReadsOk() {
        ConfigVerifier.verify(List.of(
            new FakeDevice(pass("FL Drive", 2), pass("FL Steer", 3)),
            new FakeDevice(pass("Flywheel", 10))));
        assertEquals("OK", status());
        assertEquals("", faults());
        for (String name : new String[] { "FL Drive", "FL Steer", "Flywheel" }) {
            assertEquals("OK", dash.text("ConfigVerifier/" + name), name);
        }
    }

    @Test
    void oneFailedMotorFailsTheRunAndIsNamed() {
        ConfigVerifier.verify(List.of(
            new FakeDevice(pass("FL Drive", 2), applyFailed("FL Steer", 3)),
            new FakeDevice(pass("Flywheel", 10))));
        assertTrue(status().startsWith("1 FAULT"), status());
        assertTrue(faults().contains("FL Steer (CAN 3)"), faults());
        assertFalse(faults().contains("FL Drive"), faults());
        assertEquals("FAIL", dash.text("ConfigVerifier/FL Steer"));
        assertEquals("OK", dash.text("ConfigVerifier/FL Drive"));
        assertEquals("OK", dash.text("ConfigVerifier/Flywheel"));
    }

    @Test
    void failuresFromSeveralDevicesAreAllReported() {
        ConfigVerifier.verify(List.of(
            new FakeDevice(mismatch("FL Drive", 2, "inversion: expected true got false")),
            new FakeDevice(pass("FR Drive", 4)),
            new FakeDevice(applyFailed("BL Drive", 6))));
        assertTrue(status().startsWith("2 FAULT"), status());
        assertTrue(faults().contains("FL Drive (CAN 2)"), faults());
        assertTrue(faults().contains("inversion: expected true got false"), faults());
        assertTrue(faults().contains("BL Drive (CAN 6)"), faults());
    }

    @Test
    void aPassingRunClearsEarlierFaults() {
        ConfigVerifier.verify(List.of(new FakeDevice(applyFailed("FL Drive", 2))));
        ConfigVerifier.verify(List.of(new FakeDevice(pass("FL Drive", 2))));
        assertEquals("OK", status());
        assertEquals("", faults());
        assertEquals("OK", dash.text("ConfigVerifier/FL Drive"));
    }

    @Test
    void eachDeviceIsAskedExactlyOnceEvenAfterAFailure() {
        FakeDevice first = new FakeDevice(applyFailed("A", 1));
        FakeDevice second = new FakeDevice(pass("B", 2));
        ConfigVerifier.verify(List.of(first, second));
        assertEquals(1, first.calls);
        assertEquals(1, second.calls);
    }

    @Test
    void noRegisteredDevicesSaysSo() {
        ConfigVerifier.verify(List.of());
        assertEquals("OK (no devices registered)", status());
        assertEquals("", faults());
    }

    // ── runAll ────────────────────────────────────────────────────────────────

    @Test
    void runAllIsSkippedInSimulation() {
        FakeDevice device = new FakeDevice(applyFailed("Sim", 1));
        ConfigVerifier.register(device);
        ConfigVerifier.runAll();
        assertEquals(0, device.calls);
        assertEquals("SKIPPED (simulation)", status());
        assertNull(dash.text("ConfigVerifier/Sim"));
    }
}
