package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;
import org.firstinspires.ftc.teamcode.vision.hivetags.HiveTagRules;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

/**
 * Limelight 3A vision subsystem integrating <b>Hive Vision v2.0.0</b> ({@code hivevision.dev})
 * neural game-piece detection, <b>Hive Tags</b> ({@code hivevision.dev/hivetags/}) BIOBUZZ
 * AprilTag Hive Cell tracking &amp; tip-over checking, and <b>FTControl Panels</b> dashboard
 * graphing and camera proxying.
 *
 * <h3>How Hive Vision v2.0.0, Hive Tags, and Panels Limelight Proxy ({@code :5801}) Work Together</h3>
 * <ul>
 *   <li><b>Hive Vision v2.0.0 Neural Detector ({@link PipelineMode#NEURAL_DETECTOR})</b>:
 *       Runs on Limelight pipeline slot {@link RobotConstants#LIMELIGHT_DETECTOR_PIPELINE}
 *       (default {@code 0}), classifying BIOBUZZ game elements ({@code yellow_pollen} ID 0,
 *       {@code red_nectar} ID 1, {@code blue_nectar} ID 2) on the Limelight 3A accelerator.
 *       {@link #periodic()} filters detections by {@link RobotConstants#HIVE_VISION_MIN_CONFIDENCE}
 *       and the active {@link ColorFilter}, estimates floor-plane range via {@link HiveDetection},
 *       sorts detections closest-first, and exposes {@link #getBestGamePiece()} and
 *       {@link #computeAutoChasePowers()} for autonomous and driver-assisted intake chasing.</li>
 *   <li><b>Hive Tags BIOBUZZ AprilTag Tracking ({@link PipelineMode#APRILTAG_HIVE_TAGS})</b>:
 *       Runs on Limelight pipeline slot {@link RobotConstants#LIMELIGHT_APRILTAG_PIPELINE}
 *       (default {@code 1}) using {@code tag36h11} AprilTags {@code 30..45} mounted on the
 *       BIOBUZZ Hive Cells ({@code 30..37} Red Scoring/Audience, {@code 38..45} Blue Audience/Scoring).
 *       {@link HiveTagRules} evaluates 3D tag pose (with 2D geometric fallback), checks alliance
 *       ownership, rejects upside-down cells ({@code |roll| > HIVE_MAX_TAG_ROLL_DEG}), and detects
 *       tipped Hive Cells ({@code |pitch - HIVE_BASELINE_PITCH_DEG| > HIVE_TIPPED_THRESHOLD_DEG})
 *       so the turret only auto-locks onto upright, scorable alliance Hive Cells.</li>
 *   <li><b>FTControl Panels Limelight Proxy ({@code :5801}) &amp; Live Graph</b>:
 *       Because the Limelight 3A connects to the REV Control Hub over USB-Ethernet
 *       ({@code 172.28.0.1} / {@code 172.29.0.1}), laptops on the Control Hub Wi-Fi network cannot
 *       reach {@code http://limelight.local:5801} directly without routing. FTControl Panels bridges
 *       the Limelight web UI ({@code :5801}) and MJPEG stream ({@code :5800}) through the Control Hub
 *       Wi-Fi connection so students can upload the Hive Vision v2.0.0 detector model, configure
 *       AprilTag pipeline tag sizes, inspect live bounding boxes, tune {@link RobotConstants} in
 *       Panels Configurables, and plot {@code Vision Tx (deg)} and {@code Vision Dist (in)} in the
 *       Panels Graph widget simultaneously without unplugging the Limelight from the robot.</li>
 * </ul>
 *
 * <h3>Graceful Missing-Hardware Behavior</h3>
 * <p>If no Limelight 3A is plugged in or configured in the active Driver Station Robot Configuration,
 * {@link #init(HardwareMap)} catches the lookup exception, marks {@link #isHardwarePresent()} as
 * {@code false}, and every query method cleanly returns empty lists, {@code null} / {@link Optional#empty()},
 * {@code false}, or {@link DrivePowers#zero()} without crashing the OpMode.
 */
public class LimelightHiveVisionSubsystem implements Subsystem {

    /**
     * Active Limelight 3A vision pipeline mode.
     */
    public enum PipelineMode {
        /** Hive Vision v2.0.0 neural object detector pipeline ({@link RobotConstants#LIMELIGHT_DETECTOR_PIPELINE}). */
        NEURAL_DETECTOR,

        /** BIOBUZZ AprilTag ({@code tag36h11} IDs 30&ndash;45) Hive Cell pipeline ({@link RobotConstants#LIMELIGHT_APRILTAG_PIPELINE}). */
        APRILTAG_HIVE_TAGS
    }

    /**
     * Game-piece color filter applied to Hive Vision v2.0.0 neural detector results.
     */
    public enum ColorFilter {
        /** Accept all recognized BIOBUZZ game pieces (Yellow Pollen, Red Nectar, and Blue Nectar). */
        ALL,

        /** Accept only neutral {@link HivePieceType#YELLOW_POLLEN}. */
        YELLOW_ONLY,

        /** Accept only {@link HivePieceType#RED_NECTAR}. */
        RED_ONLY,

        /** Accept only {@link HivePieceType#BLUE_NECTAR}. */
        BLUE_ONLY,

        /** Accept neutral {@link HivePieceType#YELLOW_POLLEN} plus Nectar matching {@link RobotConstants#IS_RED_ALLIANCE}. */
        ALLIANCE_AND_POLLEN
    }

    private static final Comparator<HiveDetection> DETECTION_PRIORITY_ORDER = new Comparator<HiveDetection>() {
        @Override
        public int compare(HiveDetection a, HiveDetection b) {
            int distCmp = Double.compare(a.groundDistanceInches, b.groundDistanceInches);
            if (distCmp != 0) {
                return distCmp;
            }
            int txCmp = Double.compare(Math.abs(a.txDeg), Math.abs(b.txDeg));
            if (txCmp != 0) {
                return txCmp;
            }
            return Double.compare(b.confidence, a.confidence);
        }
    };

    private Limelight3A limelight = null;
    private boolean hardwarePresent = false;
    private int activePipelineIndex = -1;

    private PipelineMode pipelineMode = PipelineMode.NEURAL_DETECTOR;
    private ColorFilter colorFilter = ColorFilter.ALLIANCE_AND_POLLEN;

    private LLResult latestResult = null;
    private List<LLResultTypes.DetectorResult> cachedRawDetectorResults = Collections.emptyList();
    private List<HiveDetection> detections = Collections.emptyList();
    private HiveDetection bestGamePiece = null;

    private List<HiveTagRules.HiveCellTarget> hiveTargets = Collections.emptyList();
    private HiveTagRules.HiveCellTarget bestHiveTarget = null;
    private boolean nearestHiveTipped = false;
    private String hiveStatusReason = "Limelight not initialized";

    /**
     * Looks up and starts the {@link Limelight3A} device configured under
     * {@link RobotConstants#LIMELIGHT_NAME}.
     *
     * <p>Applies {@link RobotConstants#LIMELIGHT_POLL_RATE_HZ}, switches to the pipeline slot
     * matching {@link #getPipelineMode()}, and invokes {@link Limelight3A#start()}. Safely degrades
     * to no-op mode ({@link #isHardwarePresent()} {@code == false}) if the Limelight is absent.
     *
     * @param hardwareMap active OpMode hardware map
     */
    @Override
    public void init(HardwareMap hardwareMap) {
        clearCachedFrameState("Limelight not initialized");
        limelight = null;
        hardwarePresent = false;
        activePipelineIndex = -1;

        if (hardwareMap == null) {
            hiveStatusReason = "HardwareMap unavailable";
            return;
        }

        try {
            limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_NAME);
        } catch (Exception e) {
            limelight = null;
            hardwarePresent = false;
            hiveStatusReason = "Limelight '" + RobotConstants.LIMELIGHT_NAME + "' missing";
            return;
        }

        if (limelight == null) {
            hardwarePresent = false;
            hiveStatusReason = "Limelight '" + RobotConstants.LIMELIGHT_NAME + "' missing";
            return;
        }

        try {
            int pollHz = Math.max(1, Math.min(120, RobotConstants.LIMELIGHT_POLL_RATE_HZ));
            limelight.setPollRateHz(pollHz);
            int targetPipeline = resolvePipelineIndex(pipelineMode);
            limelight.pipelineSwitch(targetPipeline);
            activePipelineIndex = targetPipeline;
            limelight.start();
            hardwarePresent = true;
            hiveStatusReason = "Waiting for Limelight frames";
        } catch (Exception e) {
            limelight = null;
            hardwarePresent = false;
            hiveStatusReason = "Limelight init failed: " + e.getClass().getSimpleName();
        }
    }

    /**
     * Polls and caches the latest {@link LLResult} from the Limelight 3A, updating filtered
     * {@link HiveDetection} game pieces and {@link HiveTagRules.HiveCellTarget} AprilTag evaluations.
     */
    @Override
    public void periodic() {
        if (!hardwarePresent || limelight == null) {
            return;
        }

        // Keep pipeline synced if pipeline numbers were edited live in Panels Configurables.
        int desiredPipeline = resolvePipelineIndex(pipelineMode);
        if (desiredPipeline != activePipelineIndex) {
            switchHardwarePipelineSafely(desiredPipeline);
        }

        LLResult result;
        try {
            result = limelight.getLatestResult();
        } catch (Exception e) {
            clearCachedFrameState("Limelight read error");
            return;
        }

        latestResult = result;
        if (result == null) {
            boolean connected = isConnected();
            clearCachedFrameState(connected ? "Waiting for Limelight frames" : "Limelight USB disconnected");
            return;
        }

        // 1. Parse Hive Vision v2.0.0 neural detector results.
        List<LLResultTypes.DetectorResult> rawDetectors = result.getDetectorResults();
        this.cachedRawDetectorResults = (rawDetectors != null)
                ? rawDetectors
                : Collections.<LLResultTypes.DetectorResult>emptyList();
        rebuildFilteredDetections(this.cachedRawDetectorResults);

        // 2. Parse BIOBUZZ Hive Tags AprilTag fiducial results.
        List<LLResultTypes.FiducialResult> rawFiducials = result.getFiducialResults();
        this.hiveTargets = HiveTagRules.evaluateFiducials(rawFiducials, RobotConstants.IS_RED_ALLIANCE);
        this.bestHiveTarget = HiveTagRules.bestScorableTarget(this.hiveTargets);

        HiveTagRules.HiveCellTarget nearest = HiveTagRules.nearestTarget(this.hiveTargets);
        this.nearestHiveTipped = (nearest != null && nearest.tipped);
        this.hiveStatusReason = HiveTagRules.noTargetReason(this.hiveTargets, RobotConstants.IS_RED_ALLIANCE);
    }

    /**
     * Switches the active vision {@link PipelineMode} and commands {@link Limelight3A#pipelineSwitch(int)}
     * when hardware is online.
     *
     * @param mode target pipeline mode (ignored if {@code null})
     */
    public void setPipelineMode(PipelineMode mode) {
        if (mode == null) {
            return;
        }
        this.pipelineMode = mode;
        int desiredPipeline = resolvePipelineIndex(mode);
        if (hardwarePresent && limelight != null && desiredPipeline != activePipelineIndex) {
            switchHardwarePipelineSafely(desiredPipeline);
        }
    }

    /**
     * Returns the currently selected {@link PipelineMode}.
     *
     * @return non-null active {@link PipelineMode}
     */
    public PipelineMode getPipelineMode() {
        return pipelineMode;
    }

    /**
     * Sets the active game-piece {@link ColorFilter} for neural detections and immediately refreshes
     * {@link #getDetections()} and {@link #getBestGamePiece()}.
     *
     * @param filter non-null color filter (ignored if {@code null})
     */
    public void setColorFilter(ColorFilter filter) {
        if (filter == null) {
            return;
        }
        this.colorFilter = filter;
        rebuildFilteredDetections(this.cachedRawDetectorResults);
    }

    /**
     * Returns the active game-piece {@link ColorFilter}.
     *
     * @return non-null active {@link ColorFilter}
     */
    public ColorFilter getColorFilter() {
        return colorFilter;
    }

    /**
     * Returns all neural detections from the latest frame that meet
     * {@link RobotConstants#HIVE_VISION_MIN_CONFIDENCE} and match {@link #getColorFilter()},
     * sorted closest-first by {@link HiveDetection#groundDistanceInches}.
     *
     * @return non-null immutable list of filtered {@link HiveDetection}s (empty when none or hardware absent)
     */
    public List<HiveDetection> getDetections() {
        return detections;
    }

    /**
     * Returns the highest-priority (closest) filtered game piece from the latest frame, or {@code null}
     * if no matching game piece is detected.
     *
     * @return best {@link HiveDetection}, or {@code null}
     */
    public HiveDetection getBestGamePiece() {
        return bestGamePiece;
    }

    /**
     * Returns an {@link Optional} wrapping {@link #getBestGamePiece()}.
     *
     * @return {@link Optional} containing the best filtered game piece, or {@link Optional#empty()}
     */
    public Optional<HiveDetection> findBestGamePiece() {
        return Optional.ofNullable(bestGamePiece);
    }

    /**
     * Returns all evaluated AprilTag {@link HiveTagRules.HiveCellTarget} entries from the latest frame,
     * sorted closest-first.
     *
     * @return non-null immutable list of evaluated {@link HiveTagRules.HiveCellTarget}s
     */
    public List<HiveTagRules.HiveCellTarget> getHiveTargets() {
        return hiveTargets;
    }

    /**
     * Returns the closest scorable BIOBUZZ Hive Cell target matching our alliance that is upright,
     * within roll limits, and within range, or {@code null} if no scorable Hive Cell is visible.
     *
     * @return best scorable {@link HiveTagRules.HiveCellTarget}, or {@code null}
     */
    public HiveTagRules.HiveCellTarget getBestHiveTarget() {
        return bestHiveTarget;
    }

    /**
     * Returns an {@link Optional} wrapping {@link #getBestHiveTarget()}.
     *
     * @return {@link Optional} containing the best scorable Hive Cell target, or {@link Optional#empty()}
     */
    public Optional<HiveTagRules.HiveCellTarget> findBestHiveTarget() {
        return Optional.ofNullable(bestHiveTarget);
    }

    /**
     * Returns {@code true} when the physically nearest visible AprilTag is detected as tipped over
     * ({@code |pitchDeg - HIVE_BASELINE_PITCH_DEG| > HIVE_TIPPED_THRESHOLD_DEG}).
     *
     * @return {@code true} if the nearest detected tag reports a tipped cell, else {@code false}
     */
    public boolean isNearestHiveTipped() {
        return nearestHiveTipped;
    }

    /**
     * Returns a concise, driver-readable explanation of the current Hive Tag status (either the
     * active scorable tag summary or the exact reason why no tag is scorable).
     *
     * @return non-null status / rejection reason string
     */
    public String getHiveStatusReason() {
        return hiveStatusReason;
    }

    /**
     * Returns the horizontal aiming error {@code txDeg} ({@code +right}, {@code -left}) for the
     * active {@link PipelineMode}:
     * <ul>
     *   <li>In {@link PipelineMode#APRILTAG_HIVE_TAGS}: {@code bestHiveTarget.txDeg} if a scorable
     *       Hive Cell is locked, otherwise {@code null}.</li>
     *   <li>In {@link PipelineMode#NEURAL_DETECTOR}: {@code bestGamePiece.txDeg} if a matching game
     *       piece is locked, otherwise {@code null}.</li>
     * </ul>
     *
     * @return horizontal target offset in degrees ({@code +right}), or {@code null} if no valid target
     */
    public Double getAimTxDeg() {
        if (!hardwarePresent) {
            return null;
        }
        if (pipelineMode == PipelineMode.APRILTAG_HIVE_TAGS) {
            return (bestHiveTarget != null) ? Double.valueOf(bestHiveTarget.txDeg) : null;
        }
        return (bestGamePiece != null) ? Double.valueOf(bestGamePiece.txDeg) : null;
    }

    /**
     * Computes robot-centric {@link DrivePowers} to steer toward and approach {@link #getBestGamePiece()}
     * using {@link RobotConstants#AUTO_CHASE_TURN_KP}, {@link RobotConstants#AUTO_CHASE_FORWARD_KP}, and
     * {@link RobotConstants#AUTO_CHASE_MAX_FORWARD}.
     *
     * <p>Sign convention: Limelight {@code txDeg > 0} indicates a target to the right of centerline,
     * while Pedro Pathing {@code DrivePowers.turn() > 0} commands counter-clockwise (left) yaw, so
     * yaw power is {@code -txDeg * AUTO_CHASE_TURN_KP}. Returns {@link DrivePowers#zero()} when
     * hardware is absent or no valid game piece is detected.
     *
     * @return non-null robot-centric {@link DrivePowers} ({@code forward}, {@code strafe = 0}, {@code turn})
     */
    public DrivePowers computeAutoChasePowers() {
        HiveDetection target = bestGamePiece;
        if (!hardwarePresent || target == null) {
            return DrivePowers.zero();
        }

        double maxForward = clamp(RobotConstants.AUTO_CHASE_MAX_FORWARD, 0.0, 1.0);
        double forwardGain = Math.max(0.0, sanitizeFinite(RobotConstants.AUTO_CHASE_FORWARD_KP, 0.0));
        double turnGain = sanitizeFinite(RobotConstants.AUTO_CHASE_TURN_KP, 0.0);

        double forwardPower = clamp(target.groundDistanceInches * forwardGain, 0.0, maxForward);
        double turnPower = clamp(-target.txDeg * turnGain, -1.0, 1.0);

        return new DrivePowers(forwardPower, 0.0, turnPower);
    }

    /**
     * Returns whether the Limelight 3A is both present in {@link HardwareMap} and actively connected
     * over USB-Ethernet.
     *
     * @return {@code true} if hardware is present and {@link Limelight3A#isConnected()} is {@code true}
     */
    public boolean isConnected() {
        if (!hardwarePresent || limelight == null) {
            return false;
        }
        try {
            return limelight.isConnected();
        } catch (Exception e) {
            return false;
        }
    }

    /**
     * Returns the raw cached {@link LLResult} from the most recent {@link #periodic()} cycle,
     * or {@code null} if unavailable.
     *
     * @return latest {@link LLResult}, or {@code null}
     */
    public LLResult getLatestResult() {
        return latestResult;
    }

    /**
     * Returns the underlying {@link Limelight3A} hardware instance, or {@code null} when absent.
     *
     * @return {@link Limelight3A} device, or {@code null}
     */
    public Limelight3A getLimelight() {
        return limelight;
    }

    /**
     * Publishes vision status, active detections, Hive Tag diagnostics, and {@link Locale#US}-formatted
     * {@code Vision Tx (deg)} and {@code Vision Dist (in)} keys for FTControl Panels Graph plotting.
     *
     * @param telemetry Driver Station or joined Panels telemetry sink
     */
    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }

        if (!hardwarePresent) {
            telemetry.addData("Vision Hardware", "MISSING (" + RobotConstants.LIMELIGHT_NAME + ")");
            telemetry.addData("Vision Mode", pipelineMode.name());
            telemetry.addData("Vision Tx (deg)", String.format(Locale.US, "%.2f", 0.0));
            telemetry.addData("Vision Dist (in)", String.format(Locale.US, "%.2f", 0.0));
            return;
        }

        telemetry.addData("Vision Hardware", isConnected() ? "CONNECTED" : "DISCONNECTED");
        telemetry.addData("Vision Mode", pipelineMode.name());
        telemetry.addData("Vision Filter", colorFilter.name());

        Double activeTx = getAimTxDeg();
        double activeDist = getActiveTargetDistanceInches();
        telemetry.addData(
                "Vision Tx (deg)",
                String.format(Locale.US, "%.2f", activeTx != null ? activeTx.doubleValue() : 0.0)
        );
        telemetry.addData(
                "Vision Dist (in)",
                String.format(Locale.US, "%.2f", activeDist)
        );

        telemetry.addData("Vision Piece Count", detections.size());
        if (bestGamePiece != null) {
            telemetry.addData(
                    "Vision Best Piece",
                    String.format(
                            Locale.US,
                            "%s (conf %.2f, tx %.1f deg, %.1f in)",
                            bestGamePiece.type.name(),
                            bestGamePiece.confidence,
                            bestGamePiece.txDeg,
                            bestGamePiece.groundDistanceInches
                    )
            );
        } else {
            telemetry.addData("Vision Best Piece", "NONE");
        }

        if (bestHiveTarget != null) {
            telemetry.addData(
                    "Hive Target",
                    String.format(
                            Locale.US,
                            "ID %d [%s] (tx %.1f deg, %.1f in)",
                            bestHiveTarget.tagId,
                            bestHiveTarget.getClusterName(),
                            bestHiveTarget.txDeg,
                            bestHiveTarget.rangeInches
                    )
            );
        } else {
            telemetry.addData("Hive Target", "NONE");
        }
        telemetry.addData("Hive Nearest Tipped", nearestHiveTipped);
        telemetry.addData("Hive Status", hiveStatusReason);
    }

    /**
     * Stops Limelight polling cleanly when the OpMode terminates.
     */
    @Override
    public void stop() {
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {
                // Ignore USB teardown races during OpMode stop.
            }
        }
    }

    @Override
    public boolean isHardwarePresent() {
        return hardwarePresent;
    }

    private void rebuildFilteredDetections(List<LLResultTypes.DetectorResult> rawDetectors) {
        if (rawDetectors == null || rawDetectors.isEmpty()) {
            this.detections = Collections.emptyList();
            this.bestGamePiece = null;
            return;
        }

        double minConfidence = clamp(RobotConstants.HIVE_VISION_MIN_CONFIDENCE, 0.0, 1.0);
        boolean isRedAlliance = RobotConstants.IS_RED_ALLIANCE;
        List<HiveDetection> filtered = new ArrayList<>(rawDetectors.size());

        for (LLResultTypes.DetectorResult raw : rawDetectors) {
            if (raw == null || !Double.isFinite(raw.getConfidence()) || raw.getConfidence() < minConfidence) {
                continue;
            }
            HiveDetection detection = HiveDetection.fromDetectorResult(raw);
            if (detection != null && matchesColorFilter(detection.type, this.colorFilter, isRedAlliance)) {
                filtered.add(detection);
            }
        }

        Collections.sort(filtered, DETECTION_PRIORITY_ORDER);
        this.detections = Collections.unmodifiableList(filtered);
        this.bestGamePiece = filtered.isEmpty() ? null : filtered.get(0);
    }

    private static boolean matchesColorFilter(
            HivePieceType type,
            ColorFilter filter,
            boolean isRedAlliance
    ) {
        if (type == null || type == HivePieceType.UNKNOWN) {
            return false;
        }
        if (filter == null) {
            return true;
        }
        switch (filter) {
            case YELLOW_ONLY:
                return type == HivePieceType.YELLOW_POLLEN;
            case RED_ONLY:
                return type == HivePieceType.RED_NECTAR;
            case BLUE_ONLY:
                return type == HivePieceType.BLUE_NECTAR;
            case ALLIANCE_AND_POLLEN:
                return type.isLegalForAlliance(isRedAlliance);
            case ALL:
            default:
                return true;
        }
    }

    private double getActiveTargetDistanceInches() {
        if (pipelineMode == PipelineMode.APRILTAG_HIVE_TAGS) {
            if (bestHiveTarget != null && Double.isFinite(bestHiveTarget.rangeInches)) {
                return bestHiveTarget.rangeInches;
            }
            return 0.0;
        }
        return (bestGamePiece != null) ? bestGamePiece.groundDistanceInches : 0.0;
    }

    private static int resolvePipelineIndex(PipelineMode mode) {
        int rawIndex = (mode == PipelineMode.APRILTAG_HIVE_TAGS)
                ? RobotConstants.LIMELIGHT_APRILTAG_PIPELINE
                : RobotConstants.LIMELIGHT_DETECTOR_PIPELINE;
        return Math.max(0, Math.min(9, rawIndex));
    }

    private void switchHardwarePipelineSafely(int targetPipeline) {
        if (limelight == null) {
            return;
        }
        try {
            limelight.pipelineSwitch(targetPipeline);
            activePipelineIndex = targetPipeline;
        } catch (Exception ignored) {
            // Keep running cleanly if Limelight HTTP endpoint is momentarily busy booting.
        }
    }

    private void clearCachedFrameState(String reason) {
        this.latestResult = null;
        this.cachedRawDetectorResults = Collections.emptyList();
        this.detections = Collections.emptyList();
        this.bestGamePiece = null;
        this.hiveTargets = Collections.emptyList();
        this.bestHiveTarget = null;
        this.nearestHiveTipped = false;
        this.hiveStatusReason = reason;
    }

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double clamp(double value, double min, double max) {
        if (!Double.isFinite(value)) {
            return min;
        }
        return Math.max(min, Math.min(max, value));
    }
}
