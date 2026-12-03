package frc.robot.subsystems.vision;

import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import frc.lib.util.Dashboard;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.AprilTagIgnore;
import frc.robot.constants.VisionConstants;
import frc.robot.util.AprilTagFieldCal;
import frc.lib.util.RobotLogger;
import frc.lib.util.Units;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

/**
 * Single public interface for all vision data.
 * AprilTagFieldCalTab, RobotContainer, and all commands/middleware
 * read from this class only — nothing reaches into internal objects directly.
 *
 * <h2>Internal objects</h2>
 *
 * <ul>
 *   <li>{@code AprilTagFieldCal} — field layout, per-tag offsets, geometry</li>
 *   <li>{@code VisionHealthMonitor} — pre-match validation, health tracking</li>
 * </ul>
 *
 * <p>These are not accessible from outside — all access goes through
 * the public methods below.
 */
public class VisionSubsystem extends SubsystemBase {

    // ── Internal objects — not accessible from outside ────────────────────────
    private final AprilTagFieldCal    fieldCal;
    private final VisionHealthMonitor healthMonitor;

    // ── Cameras ───────────────────────────────────────────────────────────────
    private final PhotonCamera frontCamera;
    private final PhotonCamera rearCamera;

    // Newest result per camera — read once per loop by latestResult()
    private PhotonPipelineResult frontResult = new PhotonPipelineResult();
    private PhotonPipelineResult rearResult  = new PhotonPipelineResult();

    // ── Pose estimators (rebuilt when calibration changes) ────────────────────
    private PhotonPoseEstimator frontEstimator;
    private PhotonPoseEstimator rearEstimator;

    // ── Current pose estimates ────────────────────────────────────────────────
    private RobotPoseEstimate frontPose = RobotPoseEstimate.invalid();
    private RobotPoseEstimate rearPose  = RobotPoseEstimate.invalid();
    private RobotPoseEstimate bestPose  = RobotPoseEstimate.invalid();

    // ── Per-tag readings for AprilTagFieldCalTab ──────────────────────────────
    private final Map<Integer, Map<String, TagReading>> tagReadings = new HashMap<>();

    // ── Outlier rejection ─────────────────────────────────────────────────────
    private Pose3d lastAcceptedFront = null;
    private Pose3d lastAcceptedRear  = null;

    // ── Alliance change detection ─────────────────────────────────────────────
    private Optional<Alliance> lastKnownAlliance = Optional.empty();

    // ─────────────────────────────────────────────────────────────────────────
    // Inner record: one camera's reading of one tag
    // ─────────────────────────────────────────────────────────────────────────

    public record TagReading(
        int     tagId,
        String  cameraName,
        boolean visible,
        Pose3d  readPose,
        Pose3d  baselinePose,
        double  deltaXInches,
        double  deltaYInches,
        double  deltaZInches,
        double  deltaYawDeg,
        double  ambiguity
    ) {
        public static TagReading notVisible(int tagId, String cameraName, Pose3d baseline) {
            return new TagReading(tagId, cameraName, false,
                null, baseline, 0, 0, 0, 0, 1.0);
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Constructor
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * @param gameYearField  Fields enum for current game year.
     *                       Set once in RobotContainer — propagates everywhere.
     */
    public VisionSubsystem(Fields gameYearField) {
        fieldCal      = new AprilTagFieldCal(gameYearField);
        healthMonitor = new VisionHealthMonitor();

        frontCamera = new PhotonCamera(VisionConstants.FRONT_CAMERA_NAME);
        rearCamera  = new PhotonCamera(VisionConstants.REAR_CAMERA_NAME);

        buildEstimators();

        Dashboard.log("Vision/Tag Ignore Rules", AprilTagIgnore.getSummary());
    }

    // ─────────────────────────────────────────────────────────────────────────
    // periodic
    // ─────────────────────────────────────────────────────────────────────────

@Override
    public void periodic() {
        Optional<Alliance> currentAlliance = MatchState.getAlliance();
        if (!currentAlliance.equals(lastKnownAlliance)) {
            lastKnownAlliance = currentAlliance;
            fieldCal.rebuildLayout();
            buildEstimators();
            Dashboard.log("Vision/Alliance",
                currentAlliance.isPresent() ? currentAlliance.get().name() : "Unknown");
        }

        frontResult = latestResult(frontCamera, frontResult);
        rearResult  = latestResult(rearCamera,  rearResult);

        frontPose = processCamera(
            frontResult, frontEstimator,
            VisionConstants.FRONT_CAMERA_NAME, lastAcceptedFront
        );
        if (frontPose.isValid) lastAcceptedFront = frontPose.pose;

        rearPose = processCamera(
            rearResult, rearEstimator,
            VisionConstants.REAR_CAMERA_NAME, lastAcceptedRear
        );
        if (rearPose.isValid) lastAcceptedRear = rearPose.pose;

        bestPose = RobotPoseEstimate.best(frontPose, rearPose);

        updateTagReadings();
        healthMonitor.update(frontPose, rearPose);
        publishTelemetry();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — pose data
    // ─────────────────────────────────────────────────────────────────────────

    public RobotPoseEstimate getBestPose()     { return bestPose; }
    public RobotPoseEstimate getFrontPose()    { return frontPose; }
    public RobotPoseEstimate getRearPose()     { return rearPose; }
    public boolean           hasValidPose()    { return bestPose.isValid; }
    public boolean           bothCamerasValid(){ return frontPose.isValid && rearPose.isValid; }

    // ── 3D pose components — available when relevant (climbing, shooting, etc.) ──

    /**
     * Robot height above floor from best vision estimate (meters).
     * Useful when robot is on an elevated surface or climbing structure.
     * Returns 0.0 if no valid pose.
     */
    public double getBestPoseZ() {
        return bestPose.isValid ? bestPose.pose.getZ() : 0.0;
    }

    /**
     * Robot pitch angle from best vision estimate (radians, positive = nose up).
     * Useful for detecting tilt during climbing or on uneven surfaces.
     * Returns 0.0 if no valid pose.
     */
    public double getBestPosePitch() {
        return bestPose.isValid ? bestPose.pose.getRotation().getY() : 0.0;
    }

    /**
     * Robot roll angle from best vision estimate (radians, positive = right side up).
     * Useful for detecting tilt during climbing or on uneven surfaces.
     * Returns 0.0 if no valid pose.
     */
    public double getBestPoseRoll() {
        return bestPose.isValid ? bestPose.pose.getRotation().getX() : 0.0;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — per-tag readings (for AprilTagFieldCalTab)
    // ─────────────────────────────────────────────────────────────────────────

    public Map<Integer, Map<String, TagReading>> getTagReadings() {
        return java.util.Collections.unmodifiableMap(tagReadings);
    }

    public Optional<TagReading> getTagReading(int tagId, String cameraName) {
        Map<String, TagReading> byCamera = tagReadings.get(tagId);
        if (byCamera == null) return Optional.empty();
        return Optional.ofNullable(byCamera.get(cameraName));
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — field geometry
    // ─────────────────────────────────────────────────────────────────────────

    public double[] getFarCornerFt()   { return fieldCal.getFarCornerFt(); }
    public double   getFieldLengthFt() { return fieldCal.getFieldLengthFt(); }
    public double   getFieldWidthFt()  { return fieldCal.getFieldWidthFt(); }
    public double   getFieldLengthM()  { return fieldCal.getFieldLengthM(); }
    public double   getFieldWidthM()   { return fieldCal.getFieldWidthM(); }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — health
    // ─────────────────────────────────────────────────────────────────────────

    public boolean                          isHealthy()       { return healthMonitor.isOverallHealthy(); }
    public VisionHealthMonitor.HealthStatus getHealthStatus() { return healthMonitor.getOverallStatus(); }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — calibration
    // ─────────────────────────────────────────────────────────────────────────

    public void setTagOffset(int tagId,
                              double xInches, double yInches, double zInches,
                              double rollDeg,  double pitchDeg, double yawDeg) {
        fieldCal.setTagOffset(tagId, xInches, yInches, zInches, rollDeg, pitchDeg, yawDeg);
    }

    public void clearTagOffset(int tagId)  { fieldCal.clearTagOffset(tagId); }
    public void clearAllOffsets()           { fieldCal.clearAllOffsets(); }

    public Map<Integer, org.wpilib.math.geometry.Transform3d> getTagOffsets() {
        return fieldCal.getTagOffsets();
    }

    public void rebuildEstimators() {
        fieldCal.rebuildLayout();
        buildEstimators();
        Dashboard.log("FieldCal/Status", "Estimators rebuilt");
    }

    /**
     * Generates a formatted Java code snippet representing all current
     * non-zero tag offsets. Published to three destinations:
     * 1. NetworkTables key (AprilTagFieldCalWatch.py saves to file on laptop)
     * 2. NetworkTables clipboard key (AprilTagFieldCalWatch.py copies to clipboard)
     * 3. File on roboRIO at VisionConstants.OFFSETS_ROBORIO_PATH
     */
    public void generateOffsetsOutput() {
        String snippet = buildOffsetsSnippet();

        Dashboard.log(VisionConstants.OFFSETS_OUTPUT_NT_KEY,    snippet);
        Dashboard.log(VisionConstants.OFFSETS_CLIPBOARD_NT_KEY, snippet);

        writeToRoboRIO(snippet);

        Dashboard.log("FieldCal/Last Generated",
            new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss")
                .format(new java.util.Date()));
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Public API — pre-match validation
    // ─────────────────────────────────────────────────────────────────────────

    public void setExpectedStartPose(Pose3d pose) { healthMonitor.setExpectedStartPose(pose); }
    public void clearExpectedStartPose()           { healthMonitor.clearExpectedStartPose(); }

    // ─────────────────────────────────────────────────────────────────────────
    // Internal — camera processing
    // ─────────────────────────────────────────────────────────────────────────

    /**
     * The newest pipeline result from {@code camera}, or {@code previous} when no
     * new frame arrived this loop — what getLatestResult() returned before it was
     * deprecated. Call once per camera per loop: getAllUnreadResults() consumes.
     */
    static PhotonPipelineResult latestResult(PhotonCamera camera, PhotonPipelineResult previous) {
        List<PhotonPipelineResult> unread = camera.getAllUnreadResults();
        return unread.isEmpty() ? previous : unread.get(unread.size() - 1);
    }

    private RobotPoseEstimate processCamera(
            PhotonPipelineResult result,
            PhotonPoseEstimator estimator,
            String name,
            Pose3d lastAccepted) {

        if (!result.hasTargets()) {
            Dashboard.log("Vision/" + name + "/Has Target", false);
            return RobotPoseEstimate.invalid();
        }

        Dashboard.log("Vision/" + name + "/Has Target", true);

        int    tagCount  = result.getTargets().size();
        double ambiguity = result.getBestTarget().getPoseAmbiguity();
        Dashboard.log("Vision/" + name + "/Ambiguity", ambiguity);

        if (tagCount < VisionConstants.MIN_TAGS_FOR_ESTIMATE) {
            Dashboard.log("Vision/" + name + "/Rejected",
                "Too few tags: " + tagCount);
            return RobotPoseEstimate.invalid();
        }

        if (ambiguity > VisionConstants.MAX_AMBIGUITY) {
            Dashboard.log("Vision/" + name + "/Rejected",
                "High ambiguity: " + String.format("%.3f", ambiguity));
            return RobotPoseEstimate.invalid();
        }

        // Multi-tag PnP on the coprocessor, falling back to lowest ambiguity
        var estimated = estimator.estimateCoprocMultiTagPose(result);
        if (estimated.isEmpty()) estimated = estimator.estimateLowestAmbiguityPose(result);
        if (estimated.isEmpty()) {
            Dashboard.log("Vision/" + name + "/Rejected", "Estimator empty");
            return RobotPoseEstimate.invalid();
        }

        Pose3d pose3d    = estimated.get().estimatedPose;
        double timestamp = estimated.get().timestampSeconds;

        if (lastAccepted != null) {
            double jump = lastAccepted.getTranslation()
                .getDistance(pose3d.getTranslation());
            if (jump > VisionConstants.MAX_POSE_JUMP_M) {
                Dashboard.log("Vision/" + name + "/Rejected",
                    "Pose jump: " + String.format("%.2f", jump) + "m");
                return RobotPoseEstimate.invalid();
            }
        }

        Dashboard.log("Vision/" + name + "/Rejected", "none");
        return new RobotPoseEstimate(pose3d, timestamp, ambiguity, tagCount, name);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Internal — per-tag reading updates
    // ─────────────────────────────────────────────────────────────────────────

    private void updateTagReadings() {
        for (FieldTag tag : fieldCal.getAllBaseTags()) {
            int tagId = tag.getID();
            Optional<Pose3d> baseline = fieldCal.getBaselineTagPose(tagId);
            if (baseline.isEmpty()) continue;

            Map<String, TagReading> byCamera = tagReadings.computeIfAbsent(
                tagId, k -> new HashMap<>()
            );

            byCamera.put(VisionConstants.FRONT_CAMERA_NAME,
                buildTagReading(tagId, VisionConstants.FRONT_CAMERA_NAME,
                    frontResult, frontPose, baseline.get()));

            byCamera.put(VisionConstants.REAR_CAMERA_NAME,
                buildTagReading(tagId, VisionConstants.REAR_CAMERA_NAME,
                    rearResult, rearPose, baseline.get()));
        }
    }

    private TagReading buildTagReading(
            int tagId, String cameraName,
            PhotonPipelineResult result,
            RobotPoseEstimate poseEstimate,
            Pose3d baseline) {

        Optional<PhotonTrackedTarget> targetOpt = result.hasTargets()
            ? result.getTargets().stream()
                .filter(t -> t.getFiducialId() == tagId)
                .findFirst()
            : Optional.empty();

        if (targetOpt.isEmpty() || !poseEstimate.isValid) {
            return TagReading.notVisible(tagId, cameraName, baseline);
        }

        double ambiguity = targetOpt.get().getPoseAmbiguity();

        // Simplified delta — full tag reprojection is a future refinement
        return new TagReading(tagId, cameraName, true,
            baseline, baseline, 0, 0, 0, 0, ambiguity);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Internal — estimator construction
    // ─────────────────────────────────────────────────────────────────────────

    private void buildEstimators() {
        var layout = fieldCal.getCalibratedLayout();

        // Strategy is chosen per call in processCamera(); the PoseStrategy
        // constructor argument is deprecated (removed in PhotonLib 2027).
        frontEstimator = new PhotonPoseEstimator(layout, VisionConstants.FRONT_CAMERA_TRANSFORM);
        rearEstimator  = new PhotonPoseEstimator(layout, VisionConstants.REAR_CAMERA_TRANSFORM);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Internal — offset file generation
    // ─────────────────────────────────────────────────────────────────────────

    private String buildOffsetsSnippet() {
        var offsets = fieldCal.getTagOffsets();
        StringBuilder sb = new StringBuilder();
        String timestamp = new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss")
            .format(new java.util.Date());

        sb.append("// AprilTag field calibration offsets generated: ")
          .append(timestamp).append("\n");
        sb.append("// Paste into RobotContainer after constructing VisionSubsystem:\n\n");

        if (offsets.isEmpty()) {
            sb.append("// No offsets currently applied — all tags at WPILib baseline.\n");
        } else {
            offsets.forEach((tagId, transform) -> {
                double xIn  = Units.metersToInches(transform.getX());
                double yIn  = Units.metersToInches(transform.getY());
                double zIn  = Units.metersToInches(transform.getZ());
                double yDeg = Units.radToDeg(transform.getRotation().getZ());
                double pDeg = Units.radToDeg(transform.getRotation().getY());
                double rDeg = Units.radToDeg(transform.getRotation().getX());
                sb.append(String.format(
                    "vision.setTagOffset(%d, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f);\n",
                    tagId, xIn, yIn, zIn, rDeg, pDeg, yDeg));
            });
            sb.append("vision.rebuildEstimators();\n");
        }

        return sb.toString();
    }

    private void writeToRoboRIO(String content) {
        try {
            java.nio.file.Files.writeString(
                java.nio.file.Path.of(VisionConstants.OFFSETS_ROBORIO_PATH),
                content
            );
            Dashboard.log("FieldCal/RoboRIO Save", "OK");
        } catch (Exception e) {
            Dashboard.log("FieldCal/RoboRIO Save", "FAILED: " + e.getMessage());
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Internal — telemetry
    // ─────────────────────────────────────────────────────────────────────────

    private void publishTelemetry() {
        boolean hasValid      = bestPose.isValid;
        boolean bothValid     = frontPose.isValid && rearPose.isValid;
        boolean healthy       = healthMonitor.isOverallHealthy();
        String  healthStatus  = healthMonitor.getOverallStatus().name();

        Dashboard.log("Vision/Best/Valid",     hasValid);
        Dashboard.log("Vision/Best/Source",    bestPose.cameraName);
        Dashboard.log("Vision/Best/Tag Count", bestPose.tagCount);

        if (hasValid) {
            Pose3d p = bestPose.pose;
            Dashboard.log("Vision/Best/X (ft)",      Units.metersToFeet(p.getX()));
            Dashboard.log("Vision/Best/Y (ft)",      Units.metersToFeet(p.getY()));
            Dashboard.log("Vision/Best/Z (in)",      Units.metersToInches(p.getZ()));
            Dashboard.log("Vision/Best/Yaw (deg)",   Units.radToDeg(p.getRotation().getZ()));
            Dashboard.log("Vision/Best/Pitch (deg)", Units.radToDeg(p.getRotation().getY()));
            Dashboard.log("Vision/Best/Roll (deg)",  Units.radToDeg(p.getRotation().getX()));
        }

        // ── DataLog ───────────────────────────────────────────────────────────
        RobotLogger.visionHasValidPose.append(hasValid);
        RobotLogger.visionBothCamerasValid.append(bothValid);
        RobotLogger.visionHealthy.append(healthy);
        RobotLogger.visionHealthStatus.append(healthStatus);

        RobotLogger.visionBestAmbiguity.append(bestPose.ambiguity);
        RobotLogger.visionBestTagCount.append(bestPose.tagCount);
        RobotLogger.visionBestCameraName.append(bestPose.cameraName);
        RobotLogger.visionBestTimestampSecs.append(bestPose.timestampSecs);

        if (hasValid) {
            Pose3d p = bestPose.pose;
            RobotLogger.visionBestPoseX.append(p.getX());
            RobotLogger.visionBestPoseY.append(p.getY());
            RobotLogger.visionBestPoseHeadingDeg.append(Units.radToDeg(p.getRotation().getZ()));
            RobotLogger.visionBestPoseZ.append(p.getZ());
            RobotLogger.visionBestPosePitchDeg.append(Units.radToDeg(p.getRotation().getY()));
            RobotLogger.visionBestPoseRollDeg.append(Units.radToDeg(p.getRotation().getX()));
        }

        RobotLogger.visionFrontValid.append(frontPose.isValid);
        RobotLogger.visionFrontAmbiguity.append(frontPose.ambiguity);
        RobotLogger.visionFrontTagCount.append(frontPose.tagCount);
        if (frontPose.isValid) {
            RobotLogger.visionFrontPoseX.append(frontPose.pose.getX());
            RobotLogger.visionFrontPoseY.append(frontPose.pose.getY());
        }

        RobotLogger.visionRearValid.append(rearPose.isValid);
        RobotLogger.visionRearAmbiguity.append(rearPose.ambiguity);
        RobotLogger.visionRearTagCount.append(rearPose.tagCount);
        if (rearPose.isValid) {
            RobotLogger.visionRearPoseX.append(rearPose.pose.getX());
            RobotLogger.visionRearPoseY.append(rearPose.pose.getY());
        }
    }
}