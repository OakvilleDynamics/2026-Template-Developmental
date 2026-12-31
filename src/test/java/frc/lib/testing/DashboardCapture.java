package frc.lib.testing;

import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

/// Records what `Dashboard.log` publishes under one key prefix, so a test can check what the
/// operator would see. The only test code that knows how `Dashboard` publishes.
///
/// ```java
/// DashboardCapture dash = new DashboardCapture("ConfigVerifier");
/// ConfigVerifier.verify(devices);
/// assertEquals("OK", dash.text("ConfigVerifier/Status"));
/// ```
public final class DashboardCapture {

    private final MockTelemetryBackend backend = new MockTelemetryBackend();

    /// Starts recording. A later capture on the same prefix replaces this one.
    ///
    /// @param prefix first part of the dashboard keys to record, without slashes
    public DashboardCapture(String prefix) {
        TelemetryRegistry.registerBackend("/" + prefix + "/", backend);
    }

    /// Returns the last text logged to a key.
    ///
    /// @param key full dashboard key, as passed to `Dashboard.log`
    /// @return the text, or null if nothing was logged to it
    public String text(String key) {
        MockTelemetryBackend.LogStringValue v =
            backend.getLastValue("/" + key, MockTelemetryBackend.LogStringValue.class);
        return v == null ? null : v.value();
    }
}
