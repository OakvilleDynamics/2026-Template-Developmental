package frc.lib.hardware.encoder;

import org.wpilib.math.util.MathUtil;
import org.wpilib.hardware.rotation.AnalogEncoder;
import org.wpilib.hardware.discrete.AnalogInput;
import org.wpilib.system.RobotController;

/**
 * IAbsoluteEncoderIO for the Thrifty absolute magnetic encoder wired to a
 * SystemCore analog input.
 *
 * <p>SystemCore analog inputs read 0–3.3 V, so the encoder must be jumpered for
 * 3.3 V operation (on the roboRIO it ran in the default 5 V position). Its
 * output is ratiometric: one full turn spans 0 V to the rail voltage.
 *
 * <p>Reading is delegated to WPILib's AnalogEncoder, which divides by the
 * measured 3.3 V rail each read, so rail sag does not shift the angle. Units are
 * rotations (fullRange = 1); the offset is the raw rotation reading when the
 * module points in its zero direction.
 */
public class ThriftyAnalogEncoder implements IAbsoluteEncoderIO {

    private final AnalogInput   input;
    private final AnalogEncoder encoder;

    /**
     * @param analogPort SystemCore analog input channel
     * @param offsetRot  raw reading in rotations [0, 1) at the zero direction
     * @param inverted   true if the reading rises when the module turns clockwise
     *                   viewed from above
     */
    public ThriftyAnalogEncoder(int analogPort, double offsetRot, boolean inverted) {
        this.input   = new AnalogInput(analogPort);
        this.encoder = new AnalogEncoder(input, 1.0, offsetRot);
        this.encoder.setInverted(inverted);
    }

    @Override
    public double getAbsoluteAngleRad() {
        // AnalogEncoder returns [0, 1], with exactly 1 at zero when inverted — wrap to [0, 1)
        return MathUtil.inputModulus(encoder.get(), 0.0, 1.0) * 2.0 * Math.PI;
    }

    /**
     * Raw reading in rotations [0, 1), before offset and inversion. Read this
     * with the wheel pointed forward to measure the steer offset.
     */
    public double getRawRotations() {
        return input.getVoltage() / RobotController.getVoltage3V3();
    }

    /** Raw voltage for telemetry. Should span about 0 to 3.3 V over one turn. */
    public double getRawVolts() {
        return input.getVoltage();
    }
}
