package frc.lib.hardware.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import frc.lib.hardware.motor.MotorModels.MotorModel;

/// MotorModels: motor constants copied from vendor pages. Every feed-forward voltage is
/// inversely proportional to stall torque, so a wrong row makes a mechanism sag or push.
///
/// Expected values were looked up on 2026-12-30, not copied from MotorModels:
///
/// - Kraken X60, X44: WCP motor performance pages, FOC rows (CTREMotor always requests FOC)
/// - Minion: CTR dyno values, as used by WPILib's `DCMotor.getMinion()`
/// - Falcon 500: WPILib's `DCMotor.getFalcon500()`
/// - NEO (V1.1): REV product page, the "empirical" values
/// - NEO 2.0: REV product page and docs, "theoretical" stall values (no measured ones published)
/// - NEO 550, NEO Vortex: REV product pages
/// - Pulsar 775: ReCalc only; ThriftyBot's own page could not be read
class MotorModelsTest {

    private static final double EPS = 1e-12;

    private static MotorModel model(String field) {
        try {
            return (MotorModel) MotorModels.class.getField(field).get(null);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError("no motor " + field, e);
        }
    }

    private static List<MotorModel> allModels() {
        List<MotorModel> models = new ArrayList<>();
        for (var field : MotorModels.class.getFields()) {
            if (field.getType() == MotorModel.class) models.add(model(field.getName()));
        }
        return models;
    }

    @ParameterizedTest
    @CsvSource({
        // motor, stall torque N·m, stall current A, free speed RPM, free current A
        "KRAKEN_X60, 9.37, 483, 5800,  2.0",
        "KRAKEN_X44, 5.01, 329, 7368,  3.0",
        "MINION,     3.17, 211, 7704,  2.0",
        "FALCON_500, 4.69, 257, 6380,  1.5",
        "NEO,        2.60, 105, 5676,  1.8",
        "NEO_2,      3.75, 150, 5676,  1.8",
        "NEO_550,    0.97, 100, 11000, 1.4",
        "NEO_VORTEX, 3.60, 211, 6784,  3.6",
        "PULSAR_775, 3.10, 189, 7500,  2.7"
    })
    void specsMatchPublishedValues(String motor, double stallTorqueNm, double stallCurrentA,
                                   double freeSpeedRpm, double freeCurrentA) {
        MotorModel m = model(motor);
        assertEquals(stallTorqueNm, m.stallTorqueNm, EPS, "stall torque");
        assertEquals(stallCurrentA, m.stallCurrentA, EPS, "stall current");
        assertEquals(freeSpeedRpm, m.freeSpeedRpm, EPS, "free speed");
        assertEquals(freeCurrentA, m.freeCurrentA, EPS, "free current");
    }

    @Test
    void derivedConstantsFollowFromTheSpecs() {
        // 2 N·m and 100 A at stall; 6000 RPM = 200π rad/s.
        MotorModel m = new MotorModel("Test", 2.0, 100.0, 6000.0, 1.0);
        assertEquals(0.02, m.kT, EPS);
        assertEquals(0.12, m.resistance, EPS);
        assertEquals(12.0 / (200.0 * Math.PI), m.kE, EPS);
    }

    @Test
    void everyMotorIsPhysicallyPlausible() {
        // For an ideal motor kT (N·m/A) equals kE (V·s/rad). Real datasheets land close, so a
        // large gap means a mistyped digit or numbers mixed from different tables.
        for (MotorModel m : allModels()) {
            assertTrue(m.kT / m.kE > 0.8 && m.kT / m.kE < 1.25,
                m.name + ": kT " + m.kT + " vs kE " + m.kE);
            assertTrue(m.freeCurrentA > 0 && m.freeCurrentA < 0.05 * m.stallCurrentA, m.name);
        }
    }

    @Test
    void namesAreUnique() {
        Set<String> names = new HashSet<>();
        for (MotorModel m : allModels()) assertTrue(names.add(m.name), m.name);
        assertEquals(9, names.size());
    }
}
