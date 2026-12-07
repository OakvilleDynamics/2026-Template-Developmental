package frc.robot.subsystems.swerveDrive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

import frc.lib.hardware.encoder.FakeAbsoluteEncoderIO;
import frc.lib.hardware.gyro.FakeGyroIO;
import frc.lib.hardware.motor.FakeMotorIO;
import frc.lib.swerve.DriveOdometryState;
import frc.lib.swerve.SwerveModule;
import frc.lib.testing.HalExtension;
import frc.lib.util.RobotLogger;
import edu.wpi.first.util.datalog.DataLogWriter;

/**
 * DriveOdometryState frames: velocity and acceleration headings are documented as
 * field-relative (0 = field +X, CCW positive), and ShooterAimController, FF.pivotingElevator
 * and ElevatorMechanism all read them that way. The wheels and the Pigeon measure in the
 * robot frame, so SwerveDrive must rotate by the yaw (B6).
 *
 * <p>Each case drives the robot along its own forward axis; with the robot facing field +Y
 * (yaw 90°) the field-frame heading must be +90°.
 */
@ExtendWith(HalExtension.class)
class SwerveDriveOdometryStateTest {

    private static final double EPS = 1e-6;
    private static final double[] SQUARE_IN = { 22.0, 22.0 };
    private static final double WHEEL_DIAMETER_IN = 4.0;
    private static final double WHEEL_CIRCUMFERENCE_M = Math.PI * 0.1016;

    private static int nameCounter = 0;

    @BeforeAll
    static void startLoggerInMemory() {
        // periodic() writes DataLog entries; keep them off disk.
        RobotLogger.init(new DataLogWriter(java.io.OutputStream.nullOutputStream()));
    }

    private static final class Rig {
        final FakeGyroIO gyro = new FakeGyroIO();
        final FakeMotorIO[] driveMotors = new FakeMotorIO[4];
        final SwerveDrive drive;

        Rig(double yawDeg) {
            gyro.yawDeg = yawDeg;
            SwerveModule[] modules = new SwerveModule[4];
            for (int i = 0; i < 4; i++) {
                driveMotors[i] = FakeMotorIO.withId(10 + i);
                // Steer at 0: every wheel points robot-forward
                modules[i] = new SwerveModule("OdoTest" + (nameCounter++), i,
                    driveMotors[i], FakeMotorIO.withId(20 + i), new FakeAbsoluteEncoderIO(0.0),
                    WHEEL_DIAMETER_IN);
            }
            drive = new SwerveDrive(modules, gyro, SQUARE_IN, SQUARE_IN, SQUARE_IN,
                                    WHEEL_DIAMETER_IN, new double[]{ 1.0, 0.0, 0.0 });
        }

        /** All wheels rolling robot-forward at the given speed. */
        void wheelsForward(double mps) {
            for (FakeMotorIO m : driveMotors) m.velocityRps = mps / WHEEL_CIRCUMFERENCE_M;
        }

        DriveOdometryState step() {
            drive.periodic();
            return drive.getOdometryState();
        }
    }

    @Test
    void encoderVelocityHeadingIsFieldRelativeAtZeroYaw() {
        // Control case: robot and field frames agree at yaw 0.
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(1.0, s.encoderState.linearVelocityMagnitude, EPS);
        assertEquals(0.0, s.encoderState.linearVelocityHeading, EPS);
    }

    @Test
    void encoderVelocityHeadingIsFieldRelative() {
        Rig rig = new Rig(90.0);
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(1.0, s.encoderState.linearVelocityMagnitude, EPS);
        assertEquals(Math.PI / 2, s.encoderState.linearVelocityHeading, EPS,
            "facing field +Y and driving forward moves along field +Y");
    }

    @Test
    void encoderAccelerationHeadingIsFieldRelative() {
        Rig rig = new Rig(90.0);
        rig.step();                     // at rest
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(Math.PI / 2, s.encoderState.linearAccelerationHeading, EPS);
    }

    @Test
    void brakingReadsAsBackwardAcceleration() {
        // Consumers take the forward component as magnitude × cos(heading − robot heading).
        // The magnitude used to be the signed change in speed while the heading is the
        // vector's direction, so braking read as forward acceleration (B8).
        Rig rig = new Rig(0.0);
        rig.wheelsForward(2.0);
        rig.step();
        rig.wheelsForward(1.0);         // slowing down, still moving forward
        DriveOdometryState s = rig.step();

        double mag = s.encoderState.linearAccelerationMagnitude;
        double fwd = mag * Math.cos(s.encoderState.linearAccelerationHeading);
        assertTrue(mag > 0, "magnitude must be positive, was " + mag);
        assertTrue(fwd < 0, "braking must read as backward acceleration, was " + fwd);
    }

    @Test
    void imuAccelerationAndVelocityHeadingsAreFieldRelative() {
        // The Pigeon reports acceleration along the robot's own axes.
        Rig rig = new Rig(90.0);
        rig.gyro.accelXG = 0.1;         // robot-forward
        DriveOdometryState s = rig.step();
        assertEquals(Math.PI / 2, s.imuState.linearAccelerationHeading, EPS);
        assertEquals(Math.PI / 2, s.imuState.linearVelocityHeading, EPS);
    }

    @Test
    void blendedVelocityHeadingIsFieldRelative() {
        // What ShooterAimController reads: both sources agree on +Y, so any blend is +Y.
        Rig rig = new Rig(90.0);
        rig.gyro.accelXG = 0.1;
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(Math.PI / 2, s.blendedState.linearVelocityHeading, EPS);
    }
}
