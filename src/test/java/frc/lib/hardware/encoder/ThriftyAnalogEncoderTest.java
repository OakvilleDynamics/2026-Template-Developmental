package frc.lib.hardware.encoder;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

import org.wpilib.hardware.hal.simulation.SimDeviceDataJNI;
import org.wpilib.simulation.AnalogInputSim;
import org.wpilib.simulation.RoboRioSim;

import frc.lib.testing.HalExtension;

/**
 * ThriftyAnalogEncoder against simulated analog voltages.
 *
 * <p>This encoder seeds every swerve steer motor at power-on, so an offset, wrap, or
 * inversion error here points a wheel the wrong way before the robot moves.
 *
 * <p>The encoder is ratiometric to the SystemCore 3.3 V rail: one turn spans 0 V to the rail
 * voltage. Tests set the pin voltage with {@link AnalogInputSim} and the rail with
 * {@link RoboRioSim}.
 *
 * <p>In simulation, WPILib's {@code AnalogEncoder} normally ignores the pin and returns a
 * separate sim-device value, skipping offset and inversion. This class turns that sim device
 * off, so the encoder reads the pin voltage through the same code path as on the robot.
 */
@ExtendWith(HalExtension.class)
class ThriftyAnalogEncoderTest {

    private static final double EPS = 1e-9;
    private static final int PORT = 0;
    private static final double RAIL_V = 3.3;

    /** Name prefix of the sim device WPILib's AnalogEncoder creates. */
    private static final String ENCODER_SIM_DEVICE = "AnalogEncoder";

    private ThriftyAnalogEncoder encoder;
    private AnalogInputSim pin;

    @BeforeAll
    static void readThePinNotTheSimDevice() {
        SimDeviceDataJNI.setSimDeviceEnabled(ENCODER_SIM_DEVICE, false);
    }

    @AfterAll
    static void restoreSimDevice() {
        SimDeviceDataJNI.setSimDeviceEnabled(ENCODER_SIM_DEVICE, true);
    }

    @BeforeEach
    void resetRail() {
        RoboRioSim.resetData();
        RoboRioSim.setUserVoltage3V3(RAIL_V);
    }

    @AfterEach
    void releasePort() {
        if (encoder != null) encoder.close();
    }

    /** Builds the encoder under test on {@link #PORT} and attaches the voltage sim to it. */
    private void build(double offsetRot, boolean inverted) {
        encoder = new ThriftyAnalogEncoder(PORT, offsetRot, inverted);
        pin = new AnalogInputSim(PORT);
    }

    /** Sets the pin to the voltage the encoder outputs at this raw rotation [0, 1). */
    private void setRawRotations(double rot) {
        pin.setVoltage(rot * RoboRioSim.getUserVoltage3V3());
    }

    @Test
    void readingAtTheOffsetIsExactlyZero() {
        build(0.37, false);
        setRawRotations(0.37);
        assertEquals(0.0, encoder.getAbsoluteAngleRad(), EPS);
    }

    @Test
    void quarterTurnPastTheOffsetIsHalfPi() {
        build(0.37, false);
        setRawRotations(0.62);
        assertEquals(Math.PI / 2.0, encoder.getAbsoluteAngleRad(), EPS);
    }

    @Test
    void readingJustBelowTheOffsetWrapsToJustUnderTwoPi() {
        build(0.37, false);
        setRawRotations(0.36);
        // 0.36 − 0.37 = −0.01 rot → wraps to 0.99 rot, never a negative angle
        assertEquals(0.99 * 2.0 * Math.PI, encoder.getAbsoluteAngleRad(), EPS);
    }

    @Test
    void invertedRunsTheOtherWay() {
        build(0.37, true);
        setRawRotations(0.62);   // a quarter turn up in raw reading
        assertEquals(1.5 * Math.PI, encoder.getAbsoluteAngleRad(), EPS);
    }

    @Test
    void invertedAtTheOffsetIsZeroNotTwoPi() {
        // WPILib's AnalogEncoder returns exactly 1.0 (one full turn) here when inverted;
        // the IAbsoluteEncoderIO contract is [0, 2π), so it must come back as 0.
        build(0.37, true);
        setRawRotations(0.37);
        double angle = encoder.getAbsoluteAngleRad();
        assertEquals(0.0, angle, EPS);
        assertTrue(angle < 2.0 * Math.PI, "angle must stay below 2π, was " + angle);
    }

    @Test
    void railSagDoesNotShiftTheAngle() {
        build(0.0, false);
        RoboRioSim.setUserVoltage3V3(0.95 * RAIL_V);   // rail sags 5%; the encoder's output sags with it
        setRawRotations(0.25);
        assertEquals(Math.PI / 2.0, encoder.getAbsoluteAngleRad(), EPS);
        assertEquals(0.25, encoder.getRawRotations(), EPS);
    }

    @Test
    void rawRotationsIgnoreOffsetAndInversion() {
        // getRawRotations() is what you read to measure the offset, so neither setting may touch it.
        build(0.37, true);
        setRawRotations(0.10);
        assertEquals(0.10, encoder.getRawRotations(), EPS);
        assertEquals(0.10 * RAIL_V, encoder.getRawVolts(), EPS);
    }

    @Test
    void closeReleasesThePortForReuse() {
        build(0.0, false);
        encoder.close();
        encoder = new ThriftyAnalogEncoder(PORT, 0.0, false);   // throws if the port leaked
    }
}
