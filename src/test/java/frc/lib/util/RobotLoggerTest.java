package frc.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.ByteArrayOutputStream;
import java.io.OutputStream;
import java.lang.reflect.Modifier;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;

import org.wpilib.datalog.BooleanLogEntry;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.datalog.IntegerLogEntry;
import org.wpilib.datalog.StringLogEntry;

import frc.lib.testing.HalExtension;

/// RobotLogger: the handles every subsystem logs through. A handle on the wrong path would not
/// fail anywhere; it would quietly mislabel the data used to diagnose a match.
@ExtendWith(HalExtension.class)
class RobotLoggerTest {

    /// Field, log path, type. The paths are a contract: saved AdvantageScope layouts refer to
    /// them, so changing one here should be a deliberate choice.
    private static final String EXPECTED = """
        drivePoseX               /Drive/Pose/X_m                    double
        drivePoseY               /Drive/Pose/Y_m                    double
        drivePoseHeadingDeg      /Drive/Pose/Heading_deg            double
        driveCommandedVx         /Drive/Commanded/Vx_mps            double
        driveCommandedVy         /Drive/Commanded/Vy_mps            double
        driveCommandedOmega      /Drive/Commanded/Omega_radps       double
        driveActualVx            /Drive/Actual/Vx_mps               double
        driveActualVy            /Drive/Actual/Vy_mps               double
        driveActualOmega         /Drive/Actual/Omega_radps          double
        driveEncLinVel           /Drive/Encoder/LinVel_mps          double
        driveEncAngVel           /Drive/Encoder/AngVel_radps        double
        driveEncLinAccel         /Drive/Encoder/LinAccel_mps2       double
        driveImuLinVel           /Drive/IMU/LinVel_mps              double
        driveImuAngVel           /Drive/IMU/AngVel_radps            double
        driveImuLinAccel         /Drive/IMU/LinAccel_mps2           double
        driveBlendedLinVel       /Drive/Blended/LinVel_mps          double
        driveBlendedAngVel       /Drive/Blended/AngVel_radps        double
        driveBlendedLinAccel     /Drive/Blended/LinAccel_mps2       double
        moduleSteerVolts[0]      /Swerve/FL/SteerEncoder_volts      double
        moduleSteerVolts[1]      /Swerve/FR/SteerEncoder_volts      double
        moduleSteerVolts[2]      /Swerve/BL/SteerEncoder_volts      double
        moduleSteerVolts[3]      /Swerve/BR/SteerEncoder_volts      double
        visionBestPoseX          /Vision/Best/X_m                   double
        visionBestPoseY          /Vision/Best/Y_m                   double
        visionBestPoseHeadingDeg /Vision/Best/Heading_deg           double
        visionBestPoseZ          /Vision/Best/Z_m                   double
        visionBestPosePitchDeg   /Vision/Best/Pitch_deg             double
        visionBestPoseRollDeg    /Vision/Best/Roll_deg              double
        visionBestTimestampSecs  /Vision/Best/Timestamp_s           double
        visionBestAmbiguity      /Vision/Best/Ambiguity             double
        visionBestTagCount       /Vision/Best/TagCount              int64
        visionBestCameraName     /Vision/Best/Camera                string
        visionHasValidPose       /Vision/HasValidPose               boolean
        visionBothCamerasValid   /Vision/BothCamerasValid           boolean
        visionFrontPoseX         /Vision/Front/X_m                  double
        visionFrontPoseY         /Vision/Front/Y_m                  double
        visionFrontAmbiguity     /Vision/Front/Ambiguity            double
        visionFrontTagCount      /Vision/Front/TagCount             int64
        visionFrontValid         /Vision/Front/Valid                boolean
        visionRearPoseX          /Vision/Rear/X_m                   double
        visionRearPoseY          /Vision/Rear/Y_m                   double
        visionRearAmbiguity      /Vision/Rear/Ambiguity             double
        visionRearTagCount       /Vision/Rear/TagCount              int64
        visionRearValid          /Vision/Rear/Valid                 boolean
        visionHealthy            /Vision/Healthy                    boolean
        visionHealthStatus       /Vision/HealthStatus               string
        pathfindActive           /Pathfinding/Active                boolean
        pathfindTargetX          /Pathfinding/Target/X_m            double
        pathfindTargetY          /Pathfinding/Target/Y_m            double
        pathfindTargetHeadingDeg /Pathfinding/Target/Heading_deg    double
        pathfindPoseErrorM       /Pathfinding/PoseError_m           double
        pathfindVisionStale      /Pathfinding/VisionStale           boolean
        """;

    @AfterEach
    void leaveUsableEntriesForOtherTests() {
        // The entries are static; other test classes in this JVM log through them.
        RobotLogger.createEntries(new DataLogWriter(OutputStream.nullOutputStream()));
    }

    /// Every public log entry in RobotLogger, by field name. Found by reflection, so a new
    /// field without a row in EXPECTED fails the test.
    private static Map<String, Object> entries() throws IllegalAccessException {
        Map<String, Object> entries = new TreeMap<>();
        for (var field : RobotLogger.class.getDeclaredFields()) {
            if (!Modifier.isPublic(field.getModifiers())) continue;
            Object value = field.get(null);
            if (value instanceof Object[] array) {
                for (int i = 0; i < array.length; i++) {
                    entries.put(field.getName() + "[" + i + "]", array[i]);
                }
            } else {
                entries.put(field.getName(), value);
            }
        }
        return entries;
    }

    private static void appendSomething(String name, Object entry) {
        switch (entry) {
            case DoubleLogEntry e  -> e.append(1.5);
            case IntegerLogEntry e -> e.append(2);
            case BooleanLogEntry e -> e.append(true);
            case StringLogEntry e  -> e.append("x");
            case null              -> fail(name + " was never created");
            default                -> fail(name + " has an unhandled type " + entry.getClass());
        }
    }

    /// Writes to one entry and returns "path type" of the entry that received it.
    private static String destinationOf(String name) throws IllegalAccessException {
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        DataLogWriter writer = new DataLogWriter(bytes);
        RobotLogger.createEntries(writer);
        appendSomething(name, entries().get(name));
        writer.flush();

        Map<Integer, String> started = new HashMap<>();
        List<String> destinations = new ArrayList<>();
        // forEach, not a for loop: the iterator skips a last record shorter than 16 bytes.
        new DataLogReader(ByteBuffer.wrap(bytes.toByteArray())).forEach(record -> {
            if (record.isStart()) {
                var start = record.getStartData();
                started.put(start.entry, start.name + " " + start.type);
            } else if (!record.isControl()) {
                destinations.add(started.get(record.getEntry()));
            }
        });
        assertEquals(1, destinations.size(), name + " should write one record");
        return destinations.get(0);
    }

    @Test
    void everyFieldWritesToItsDocumentedPathAndType() throws IllegalAccessException {
        Map<String, String> expected = new TreeMap<>();
        for (String row : EXPECTED.lines().toList()) {
            String[] cols = row.trim().split("\\s+");
            expected.put(cols[0], cols[1] + " " + cols[2]);
        }

        RobotLogger.createEntries(new DataLogWriter(OutputStream.nullOutputStream()));
        Map<String, String> actual = new TreeMap<>();
        for (String name : entries().keySet()) actual.put(name, destinationOf(name));

        assertEquals(expected.keySet(), actual.keySet());
        for (String name : expected.keySet()) {
            assertEquals(expected.get(name), actual.get(name), name);
        }
        assertEquals(actual.size(), actual.values().stream().distinct().count(), "shared paths");
    }

    @Test
    void initializingAgainKeepsTheFirstLog() {
        RobotLogger.init(new DataLogWriter(OutputStream.nullOutputStream()));
        DoubleLogEntry first = RobotLogger.drivePoseX;
        assertNotNull(first);

        ByteArrayOutputStream second = new ByteArrayOutputStream();
        DataLogWriter writer = new DataLogWriter(second);
        RobotLogger.init(writer);
        assertSame(first, RobotLogger.drivePoseX);

        writer.flush();
        new DataLogReader(ByteBuffer.wrap(second.toByteArray())).forEach(record ->
            assertFalse(record.isStart(), "the second log should get no entries"));
    }

    @Test
    void initWithoutALogDoesNothingOnceInitialized() {
        RobotLogger.init(new DataLogWriter(OutputStream.nullOutputStream()));
        DoubleLogEntry first = RobotLogger.drivePoseX;
        RobotLogger.init();   // must not move the entries to a DataLogManager file
        assertSame(first, RobotLogger.drivePoseX);
    }
}
