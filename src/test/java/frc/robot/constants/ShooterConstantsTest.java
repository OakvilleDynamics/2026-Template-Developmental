package frc.robot.constants;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * The robot's real shot table. It is edited often while tuning; ShotProfile rejects a bad table
 * (empty, or duplicate rows) by throwing, which would stop robot code at startup. This catches
 * that on the laptop instead.
 */
class ShooterConstantsTest {

    @Test
    void robotShotProfileBuilds() {
        assertTrue(ShooterConstants.PROFILE.table.length > 0);
    }
}
