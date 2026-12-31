package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

/// ConfigVerifyResult: passes only when the config was applied and every field read back right.
class ConfigVerifyResultTest {

    private static ConfigVerifyResult result(boolean applied, List<String> mismatches) {
        return new ConfigVerifyResult("FL Drive", 2, "CTRE TalonFX", applied, mismatches);
    }

    @Test
    void passesOnlyWhenAppliedWithNoMismatches() {
        assertTrue(result(true, List.of()).passed());
        assertFalse(result(true, List.of("inversion")).passed());
        assertFalse(result(false, List.of()).passed());
        assertFalse(result(false, List.of("inversion")).passed());
    }

    @Test
    void textNamesTheDeviceAndEveryProblem() {
        assertEquals("FL Drive (CAN 2) [CTRE TalonFX]: OK", result(true, List.of()).toString());

        String failed = result(false, List.of("inversion: bad", "neutralMode: bad")).toString();
        assertTrue(failed.startsWith("FL Drive (CAN 2) [CTRE TalonFX]: FAIL"), failed);
        assertTrue(failed.contains("apply failed"), failed);
        assertTrue(failed.contains("inversion: bad"), failed);
        assertTrue(failed.contains("neutralMode: bad"), failed);
    }

    @Test
    void aMismatchAloneDoesNotClaimTheApplyFailed() {
        assertFalse(result(true, List.of("inversion: bad")).toString().contains("apply failed"));
    }

    @Test
    void laterChangesToTheCallersListDoNotChangeTheResult() {
        List<String> mismatches = new ArrayList<>();
        ConfigVerifyResult r = result(true, mismatches);
        mismatches.add("inversion: bad");
        assertTrue(r.passed());
    }
}
