package frc.robot.subsystems.swerveDrive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

import frc.lib.hardware.encoder.FakeAbsoluteEncoderIO;
import frc.lib.hardware.gyro.FakeGyroIO;
import frc.lib.hardware.motor.FakeMotorIO;
import frc.lib.swerve.DriveInput;
import frc.lib.swerve.DriveOdometryState;
import frc.lib.swerve.SwerveModule;
import frc.lib.testing.HalExtension;
import frc.lib.util.Dashboard;
import frc.lib.util.RobotLogger;
import frc.robot.constants.SwerveConstants;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.system.Timer;
import org.wpilib.simulation.SimHooks;

/**
 * DriveOdometryState frames: velocity and acceleration headings are documented as
 * field-relative (0 = field +X, CCW positive), and ShooterAimController, FF.pivotingElevator
 * and ElevatorMechanism all read them that way. The wheels and the Pigeon measure in the
 * robot frame, so SwerveDrive must rotate by the yaw (B6).
 *
 * <p>Frame cases drive the robot along its own forward axis; with the robot facing field +Y
 * (yaw 90°) the field-frame heading must be +90°.
 *
 * <p>Sim time is paused and stepped exactly one loop (20 ms) per {@code step()}, so rates
 * (acceleration, CoR velocity) have exact expected values. The blend weight is the default
 * {@link SwerveConstants#ODOMETRY_BLEND_ALPHA} unless a test sets it.
 */
@ExtendWith(HalExtension.class)
class SwerveDriveOdometryStateTest {

    private static final double EPS = 1e-6;
    private static final double[] SQUARE_IN = { 22.0, 22.0 };
    private static final double WHEEL_DIAMETER_IN = 4.0;
    private static final double WHEEL_CIRCUMFERENCE_M = Math.PI * 0.1016;
    private static final double DT = 0.02;
    private static final double G = 9.81;                 // what SwerveDrive uses for 1 g
    private static final double ALPHA = SwerveConstants.ODOMETRY_BLEND_ALPHA;

    private static int nameCounter = 0;

    @BeforeAll
    static void startLoggerInMemory() {
        // periodic() writes DataLog entries; keep them off disk.
        RobotLogger.init(new DataLogWriter(java.io.OutputStream.nullOutputStream()));
    }

    @BeforeEach
    void pauseSimTime() {
        SimHooks.pauseTiming();
    }

    @AfterEach
    void resumeSimTime() {
        SimHooks.resumeTiming();
    }

    @AfterEach
    void restoreDefaultAlpha() {
        setAlpha(ALPHA);   // the tunable is shared by every SwerveDrive in this JVM
    }

    /** Sets the blend weight the way an operator does, from the dashboard. */
    private static void setAlpha(double alpha) {
        Dashboard.tunable("Drive/Blend Alpha", ALPHA).set(alpha);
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
            SimHooks.stepTiming(DT);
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

    // ── Rates over one loop ──────────────────────────────────────────────────

    @Test
    void stateIsZeroBeforeTheFirstLoop() {
        DriveOdometryState s = new Rig(90.0).drive.getOdometryState();
        assertEquals(0.0, s.timestampSeconds, EPS);
        for (DriveOdometryState.Bucket b : new DriveOdometryState.Bucket[] {
                s.encoderState, s.imuState, s.blendedState }) {
            assertEquals(0.0, b.linearVelocityMagnitude, EPS);
            assertEquals(0.0, b.linearAccelerationMagnitude, EPS);
            assertEquals(0.0, b.angularVelocity, EPS);
            assertEquals(0.0, b.centerOfRotation[0], EPS);
        }
    }

    @Test
    void timestampIsTheLoopTime() {
        Rig rig = new Rig(0.0);
        DriveOdometryState s = rig.step();
        assertEquals(Timer.getTimestamp(), s.timestampSeconds, EPS);
    }

    @Test
    void encoderAccelerationIsTheVelocityChangeOverOneLoop() {
        Rig rig = new Rig(0.0);
        rig.step();
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(1.0 / DT, s.encoderState.linearAccelerationMagnitude, 1e-6);
        assertEquals(0.0, s.encoderState.linearAccelerationHeading, EPS);
    }

    @Test
    void imuAngularAccelerationIsTheYawRateChangeOverOneLoop() {
        Rig rig = new Rig(0.0);
        rig.step();
        rig.gyro.yawRateDps = 90.0;
        DriveOdometryState s = rig.step();
        assertEquals(Math.PI / 2, s.imuState.angularVelocity, EPS);
        assertEquals((Math.PI / 2) / DT, s.imuState.angularAcceleration, 1e-6);
    }

    @Test
    void imuVelocityIsLastLoopsEncoderVelocityPlusOneLoopOfAcceleration() {
        // The IMU bucket is anchored to the encoders each loop, not integrated on its own, so
        // accelerometer drift can't accumulate.
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        rig.step();
        rig.gyro.accelXG = 0.5;
        DriveOdometryState s = rig.step();
        assertEquals(1.0 + 0.5 * G * DT, s.imuState.linearVelocityMagnitude, 1e-9);
        assertEquals(0.5 * G, s.imuState.linearAccelerationMagnitude, 1e-9);
    }

    @Test
    void centerOfRotationVelocityAndAccelerationAreItsRatesOfChange() {
        Rig rig = new Rig(0.0);
        rig.step();
        rig.drive.drive(new DriveInput(0, 0, 0, new Translation2d(0.2, -0.1)));
        DriveOdometryState moved = rig.step();
        DriveOdometryState held  = rig.step();      // CoR stays put

        for (DriveOdometryState.Bucket b : new DriveOdometryState.Bucket[] {
                moved.encoderState, moved.imuState, moved.blendedState }) {
            assertEquals(0.2, b.centerOfRotation[0], EPS);
            assertEquals(-0.1, b.centerOfRotation[1], EPS);
            assertEquals(0.2 / DT, b.centerOfRotationVelocity[0], 1e-6);
            assertEquals(-0.1 / DT, b.centerOfRotationVelocity[1], 1e-6);
            assertEquals(0.2 / DT / DT, b.centerOfRotationAcceleration[0], 1e-3);
        }
        assertEquals(0.0, held.blendedState.centerOfRotationVelocity[0], EPS);
        assertEquals(-0.2 / DT / DT, held.blendedState.centerOfRotationAcceleration[0], 1e-3);
    }

    // ── Blend ────────────────────────────────────────────────────────────────

    @Test
    void blendedSpeedWeightsTheEncoderByAlpha() {
        // Encoder 1 m/s; IMU 0 m/s (from rest, no acceleration).
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        DriveOdometryState s = rig.step();
        assertEquals(0.0, s.imuState.linearVelocityMagnitude, EPS);
        assertEquals(ALPHA * 1.0, s.blendedState.linearVelocityMagnitude, 1e-9);
    }

    @Test
    void blendedVelocityDirectionIsEncoderDominantLikeItsSpeed() {
        // Encoder says field +X; IMU says field +Y (1 g sideways from rest). Linear motion is
        // documented as encoder-dominant, so the blended direction must be nearer +X (B9).
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        rig.gyro.accelYG = 1.0;
        DriveOdometryState s = rig.step();
        assertEquals(0.0, s.encoderState.linearVelocityHeading, EPS);
        assertEquals(Math.PI / 2, s.imuState.linearVelocityHeading, EPS);
        assertTrue(s.blendedState.linearVelocityHeading < Math.PI / 4,
            "blended heading should be nearer the encoder's 0 than the IMU's 90°, was "
            + Math.toDegrees(s.blendedState.linearVelocityHeading) + "°");
    }

    @Test
    void aSourceReportingNoAccelerationDoesNotBendTheBlendedDirection() {
        // Constant wheel speed: the encoder reports zero acceleration, whose "heading"
        // (atan2(0, 0) = 0) means nothing. Only the IMU reports acceleration, along +Y, so any
        // weighted average of the two vectors points along +Y (B9).
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        rig.step();
        rig.gyro.accelYG = 0.01;
        DriveOdometryState s = rig.step();
        assertEquals(0.0, s.encoderState.linearAccelerationMagnitude, EPS);
        assertEquals(Math.PI / 2, s.blendedState.linearAccelerationHeading, 1e-9);
        assertEquals((1 - ALPHA) * 0.01 * G, s.blendedState.linearAccelerationMagnitude, 1e-9);
    }

    @Test
    void blendedAngularRatesAreImuDominant() {
        // Documented (DriveOdometryState, SwerveConstants): angular velocity and acceleration
        // favour the IMU. Wheels still (encoder ω = 0), IMU turning at 90°/s (B10).
        Rig rig = new Rig(0.0);
        rig.step();
        rig.gyro.yawRateDps = 90.0;
        DriveOdometryState s = rig.step();
        assertEquals(0.0, s.encoderState.angularVelocity, EPS);
        assertTrue(s.blendedState.angularVelocity > 0.5 * s.imuState.angularVelocity,
            "blended ω should be mostly the IMU's " + s.imuState.angularVelocity
            + ", was " + s.blendedState.angularVelocity);
        assertTrue(s.blendedState.angularAcceleration > 0.5 * s.imuState.angularAcceleration);
    }

    /**
     * One loop in which the two sources disagree on everything: the wheels drive along +X
     * without turning, the IMU accelerates along +Y while turning at 90°/s.
     */
    private static DriveOdometryState stepWithDisagreeingSources() {
        Rig rig = new Rig(0.0);
        rig.wheelsForward(1.0);
        rig.gyro.accelYG = 1.0;
        rig.gyro.yawRateDps = 90.0;
        return rig.step();
    }

    private static void assertLinearEquals(DriveOdometryState.Bucket expected,
                                           DriveOdometryState.Bucket actual) {
        assertEquals(expected.linearVelocityMagnitude, actual.linearVelocityMagnitude, EPS);
        assertEquals(expected.linearVelocityHeading, actual.linearVelocityHeading, EPS);
        assertEquals(expected.linearAccelerationMagnitude, actual.linearAccelerationMagnitude, EPS);
        assertEquals(expected.linearAccelerationHeading, actual.linearAccelerationHeading, EPS);
    }

    private static void assertAngularEquals(DriveOdometryState.Bucket expected,
                                            DriveOdometryState.Bucket actual) {
        assertEquals(expected.angularVelocity, actual.angularVelocity, EPS);
        assertEquals(expected.angularAcceleration, actual.angularAcceleration, EPS);
    }

    @Test
    void alphaOneUsesOnlyTheBetterSensorFromTheFirstLoop() {
        setAlpha(1.0);
        DriveOdometryState s = stepWithDisagreeingSources();
        assertLinearEquals(s.encoderState, s.blendedState);
        assertAngularEquals(s.imuState, s.blendedState);
    }

    @Test
    void alphaZeroUsesOnlyTheOtherSensorFromTheFirstLoop() {
        setAlpha(0.0);
        DriveOdometryState s = stepWithDisagreeingSources();
        assertLinearEquals(s.imuState, s.blendedState);
        assertAngularEquals(s.encoderState, s.blendedState);
    }
}
