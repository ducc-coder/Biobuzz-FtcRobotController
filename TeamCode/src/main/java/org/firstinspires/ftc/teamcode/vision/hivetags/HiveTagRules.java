package org.firstinspires.ftc.teamcode.vision.hivetags;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * BIOBUZZ Hive Cell AprilTag ({@code tag36h11}, IDs {@code 30..45}) alliance filtering,
 * 3D pose extraction, and tip-over detection rules inspired by Hive Tags
 * ({@code hivevision.dev/hivetags/}) and FTC SDK 12.0.0
 * {@code AprilTagGameDatabase.getBioBuzzTagLibrary()}.
 *
 * <h3>Official BIOBUZZ Hive Cell AprilTag Cluster Mapping</h3>
 * <p>Each movable BIOBUZZ Hive Cell carries a 4-tag {@code tag36h11} AprilTag cluster:
 * <ul>
 *   <li><b>IDs 30&ndash;33</b>: {@code RED SCORING} Hive Cell cluster (Red alliance)</li>
 *   <li><b>IDs 34&ndash;37</b>: {@code RED AUDIENCE} Hive Cell cluster (Red alliance)</li>
 *   <li><b>IDs 38&ndash;41</b>: {@code BLUE AUDIENCE} Hive Cell cluster (Blue alliance)</li>
 *   <li><b>IDs 42&ndash;45</b>: {@code BLUE SCORING} Hive Cell cluster (Blue alliance)</li>
 * </ul>
 *
 * <p>// CUSTOMIZE: If you print practice Hive Cell AprilTags with different ID ranges on a
 * classroom or scrimmage field, adjust the {@code *_START_ID} / {@code *_END_ID} constants below
 * to match your physical practice tags.
 *
 * <h3>Scorability &amp; Tip-Over Rules</h3>
 * <p>A detected Hive Cell fiducial is marked {@code scorable = true} if and only if:
 * <ol>
 *   <li>Its {@code tagId} belongs to a BIOBUZZ Hive Cell cluster ({@code 30..45}).</li>
 *   <li>Its cluster matches the active alliance ({@link RobotConstants#IS_RED_ALLIANCE}).</li>
 *   <li>Its roll / image skew satisfies {@code |rollDeg| <= HIVE_MAX_TAG_ROLL_DEG}
 *       (rejects upside-down or severely tumbled cells).</li>
 *   <li>It is <b>not</b> tipped over ({@code |pitchDeg - HIVE_BASELINE_PITCH_DEG| <= HIVE_TIPPED_THRESHOLD_DEG}
 *       whenever 3D pitch is available).</li>
 *   <li>Its estimated range satisfies {@code rangeInches <= HIVE_MAX_TARGET_RANGE_IN}.</li>
 * </ol>
 */
public final class HiveTagRules {

    // =========================================================================
    // BIOBUZZ Official Hive Cell AprilTag ID Ranges (FTC SDK 12.0.0 tag36h11)
    // // CUSTOMIZE: Verify these tag ID ranges match the tags mounted on your
    // // physical BIOBUZZ Hive Cells (official FTC SDK 12.0.0 uses 30-37 for Red
    // // Hive Cells and 38-45 for Blue Hive Cells).
    // =========================================================================

    /** Lowest official BIOBUZZ Hive Cell AprilTag ID. // CUSTOMIZE: Adjust only for non-standard practice tags. */
    public static final int MIN_HIVE_TAG_ID = 30;

    /** Highest official BIOBUZZ Hive Cell AprilTag ID. // CUSTOMIZE: Adjust only for non-standard practice tags. */
    public static final int MAX_HIVE_TAG_ID = 45;

    /** First tag ID of the Red Scoring Hive Cell 4-tag cluster (IDs 30..33). // CUSTOMIZE: Verify on field. */
    public static final int RED_SCORING_START_ID = 30;

    /** Last tag ID of the Red Scoring Hive Cell 4-tag cluster (IDs 30..33). // CUSTOMIZE: Verify on field. */
    public static final int RED_SCORING_END_ID = 33;

    /** First tag ID of the Red Audience Hive Cell 4-tag cluster (IDs 34..37). // CUSTOMIZE: Verify on field. */
    public static final int RED_AUDIENCE_START_ID = 34;

    /** Last tag ID of the Red Audience Hive Cell 4-tag cluster (IDs 34..37). // CUSTOMIZE: Verify on field. */
    public static final int RED_AUDIENCE_END_ID = 37;

    /** First tag ID of the Blue Audience Hive Cell 4-tag cluster (IDs 38..41). // CUSTOMIZE: Verify on field. */
    public static final int BLUE_AUDIENCE_START_ID = 38;

    /** Last tag ID of the Blue Audience Hive Cell 4-tag cluster (IDs 38..41). // CUSTOMIZE: Verify on field. */
    public static final int BLUE_AUDIENCE_END_ID = 41;

    /** First tag ID of the Blue Scoring Hive Cell 4-tag cluster (IDs 42..45). // CUSTOMIZE: Verify on field. */
    public static final int BLUE_SCORING_START_ID = 42;

    /** Last tag ID of the Blue Scoring Hive Cell 4-tag cluster (IDs 42..45). // CUSTOMIZE: Verify on field. */
    public static final int BLUE_SCORING_END_ID = 45;

    private static final double METERS_TO_INCHES = 39.37007874015748;
    private static final double MIN_VALID_3D_RANGE_IN = 0.25;
    private static final double APPROX_HIVE_TAG_HEIGHT_IN = 4.5;
    private static final double MIN_FALLBACK_DEPRESSION_DEG = 1.5;
    private static final double MAX_FALLBACK_DEPRESSION_DEG = 88.0;
    private static final double AREA_RANGE_SCALE_IN = 32.0;
    private static final double MIN_RANGE_IN = 2.0;
    private static final double MAX_FALLBACK_RANGE_IN = 240.0;

    /**
     * Identifies which BIOBUZZ Hive Cell 4-tag cluster an AprilTag belongs to.
     */
    public enum HiveCluster {
        RED_SCORING("RED SCORING", true),
        RED_AUDIENCE("RED AUDIENCE", true),
        BLUE_AUDIENCE("BLUE AUDIENCE", false),
        BLUE_SCORING("BLUE SCORING", false),
        UNKNOWN("UNKNOWN", false);

        private final String displayName;
        private final boolean redAlliance;

        HiveCluster(String displayName, boolean redAlliance) {
            this.displayName = displayName;
            this.redAlliance = redAlliance;
        }

        public String getDisplayName() {
            return displayName;
        }

        public boolean isKnownHiveCluster() {
            return this != UNKNOWN;
        }

        public boolean matchesAlliance(boolean isRedAlliance) {
            return this != UNKNOWN && this.redAlliance == isRedAlliance;
        }
    }

    /**
     * Immutable evaluation of a single detected BIOBUZZ Hive Cell AprilTag, capturing aiming angles,
     * 3D/geometric range, tag attitude (pitch &amp; roll), tip-over state, and alliance scorability.
     */
    public static class HiveCellTarget {

        /** Detected {@code tag36h11} AprilTag ID (expected {@code 30..45} for BIOBUZZ Hive Cells). */
        public final int tagId;

        /** Horizontal aiming offset from Limelight crosshair in degrees ({@code +right}, {@code -left}). */
        public final double txDeg;

        /** Vertical aiming offset from Limelight crosshair in degrees ({@code +up}, {@code -down}). */
        public final double tyDeg;

        /** Estimated camera-to-tag distance in inches (from 3D PnP pose when available, else geometric fallback). */
        public final double rangeInches;

        /** Tag 3D pitch angle in degrees ({@link Double#NaN} when Limelight 3D pose solving is disabled). */
        public final double pitchDeg;

        /** Tag 3D roll angle (or 2D image skew fallback) in degrees wrapped to {@code [-180, 180]}. */
        public final double rollDeg;

        /** {@code true} when {@code |pitchDeg - HIVE_BASELINE_PITCH_DEG| > HIVE_TIPPED_THRESHOLD_DEG}. */
        public final boolean tipped;

        /** {@code true} when this tag belongs to our alliance's Hive Cell, is upright, in-range, and within roll limits. */
        public final boolean scorable;

        /**
         * Constructs an evaluated {@code HiveCellTarget}.
         *
         * @param tagId       AprilTag fiducial ID
         * @param txDeg       horizontal offset in degrees ({@code +right})
         * @param tyDeg       vertical offset in degrees ({@code +up})
         * @param rangeInches camera-to-tag range in inches
         * @param pitchDeg    tag pitch in degrees (or {@link Double#NaN} if 3D pose unavailable)
         * @param rollDeg     tag roll / skew in degrees
         * @param tipped      {@code true} if the Hive Cell is detected as tipped over
         * @param scorable    {@code true} if the Hive Cell passes all alliance, tip, roll, and range checks
         */
        public HiveCellTarget(
                int tagId,
                double txDeg,
                double tyDeg,
                double rangeInches,
                double pitchDeg,
                double rollDeg,
                boolean tipped,
                boolean scorable
        ) {
            this.tagId = tagId;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.rangeInches = rangeInches;
            this.pitchDeg = pitchDeg;
            this.rollDeg = rollDeg;
            this.tipped = tipped;
            this.scorable = scorable;
        }

        public int getTagId() {
            return tagId;
        }

        public double getTxDeg() {
            return txDeg;
        }

        public double getTyDeg() {
            return tyDeg;
        }

        public double getRangeInches() {
            return rangeInches;
        }

        public double getPitchDeg() {
            return pitchDeg;
        }

        public double getRollDeg() {
            return rollDeg;
        }

        public boolean isTipped() {
            return tipped;
        }

        public boolean isScorable() {
            return scorable;
        }

        /**
         * Returns the {@link HiveCluster} corresponding to {@link #tagId}.
         *
         * @return matching {@link HiveCluster}, or {@link HiveCluster#UNKNOWN}
         */
        public HiveCluster getCluster() {
            return clusterForTagId(tagId);
        }

        /**
         * Returns a human-readable cluster name (for example, {@code "RED SCORING"}).
         *
         * @return cluster display name
         */
        public String getClusterName() {
            return getCluster().getDisplayName();
        }

        @Override
        public String toString() {
            return String.format(
                    Locale.US,
                    "HiveCellTarget{id=%d (%s), tx=%.1f, ty=%.1f, range=%.1f in, pitch=%s, roll=%.1f, tipped=%b, scorable=%b}",
                    tagId,
                    getClusterName(),
                    txDeg,
                    tyDeg,
                    rangeInches,
                    Double.isFinite(pitchDeg) ? String.format(Locale.US, "%.1f", pitchDeg) : "N/A",
                    rollDeg,
                    tipped,
                    scorable
            );
        }
    }

    private static final Comparator<HiveCellTarget> BY_RANGE_ASC = new Comparator<HiveCellTarget>() {
        @Override
        public int compare(HiveCellTarget a, HiveCellTarget b) {
            double ra = Double.isFinite(a.rangeInches) ? a.rangeInches : Double.MAX_VALUE;
            double rb = Double.isFinite(b.rangeInches) ? b.rangeInches : Double.MAX_VALUE;
            int cmp = Double.compare(ra, rb);
            if (cmp != 0) {
                return cmp;
            }
            return Double.compare(Math.abs(a.txDeg), Math.abs(b.txDeg));
        }
    };

    private HiveTagRules() {
    }

    /**
     * Maps an AprilTag ID to its official BIOBUZZ {@link HiveCluster}.
     *
     * @param tagId {@code tag36h11} fiducial ID
     * @return corresponding {@link HiveCluster}, or {@link HiveCluster#UNKNOWN} if outside {@code 30..45}
     */
    public static HiveCluster clusterForTagId(int tagId) {
        if (tagId >= RED_SCORING_START_ID && tagId <= RED_SCORING_END_ID) {
            return HiveCluster.RED_SCORING;
        }
        if (tagId >= RED_AUDIENCE_START_ID && tagId <= RED_AUDIENCE_END_ID) {
            return HiveCluster.RED_AUDIENCE;
        }
        if (tagId >= BLUE_AUDIENCE_START_ID && tagId <= BLUE_AUDIENCE_END_ID) {
            return HiveCluster.BLUE_AUDIENCE;
        }
        if (tagId >= BLUE_SCORING_START_ID && tagId <= BLUE_SCORING_END_ID) {
            return HiveCluster.BLUE_SCORING;
        }
        return HiveCluster.UNKNOWN;
    }

    /**
     * Returns {@code true} if {@code tagId} is an official BIOBUZZ Hive Cell tag ({@code 30..45}).
     *
     * @param tagId fiducial ID
     * @return {@code true} if {@code tagId} belongs to any BIOBUZZ Hive Cell cluster
     */
    public static boolean isHiveTagId(int tagId) {
        return clusterForTagId(tagId).isKnownHiveCluster();
    }

    /**
     * Returns {@code true} if {@code tagId} belongs to a Red alliance Hive Cell ({@code 30..37}).
     *
     * @param tagId fiducial ID
     * @return {@code true} for Red Scoring or Red Audience Hive Cell tags
     */
    public static boolean isRedHiveTag(int tagId) {
        HiveCluster cluster = clusterForTagId(tagId);
        return cluster == HiveCluster.RED_SCORING || cluster == HiveCluster.RED_AUDIENCE;
    }

    /**
     * Returns {@code true} if {@code tagId} belongs to a Blue alliance Hive Cell ({@code 38..45}).
     *
     * @param tagId fiducial ID
     * @return {@code true} for Blue Audience or Blue Scoring Hive Cell tags
     */
    public static boolean isBlueHiveTag(int tagId) {
        HiveCluster cluster = clusterForTagId(tagId);
        return cluster == HiveCluster.BLUE_AUDIENCE || cluster == HiveCluster.BLUE_SCORING;
    }

    /**
     * Returns {@code true} if {@code tagId} belongs to a Hive Cell owned by the specified alliance.
     *
     * @param tagId         fiducial ID
     * @param isRedAlliance {@code true} for Red alliance, {@code false} for Blue alliance
     * @return {@code true} if the tag belongs to the requested alliance's Hive Cells
     */
    public static boolean matchesAlliance(int tagId, boolean isRedAlliance) {
        return clusterForTagId(tagId).matchesAlliance(isRedAlliance);
    }

    /**
     * Checks whether a Hive Cell's measured 3D pitch deviates from
     * {@link RobotConstants#HIVE_BASELINE_PITCH_DEG} by more than
     * {@link RobotConstants#HIVE_TIPPED_THRESHOLD_DEG}.
     *
     * <p>Following Hive Tags ({@code AprilTagConfig.isTipped}), an absent 3D pitch ({@link Double#NaN})
     * never reads as tipped so 2D-only AprilTag pipelines are not falsely rejected.
     *
     * @param pitchDeg measured tag pitch in degrees (or {@link Double#NaN})
     * @return {@code true} if the cell is tipped past the configured threshold
     */
    public static boolean isTipped(double pitchDeg) {
        return isTipped(
                pitchDeg,
                RobotConstants.HIVE_BASELINE_PITCH_DEG,
                RobotConstants.HIVE_TIPPED_THRESHOLD_DEG
        );
    }

    /**
     * Checks whether {@code pitchDeg} deviates from {@code baselinePitchDeg} by more than
     * {@code Math.abs(thresholdDeg)}.
     *
     * @param pitchDeg         measured tag pitch in degrees (or {@link Double#NaN})
     * @param baselinePitchDeg upright baseline pitch in degrees
     * @param thresholdDeg     maximum allowable pitch deviation before classifying as tipped
     * @return {@code true} if finite and tipped beyond {@code thresholdDeg}
     */
    public static boolean isTipped(double pitchDeg, double baselinePitchDeg, double thresholdDeg) {
        if (!Double.isFinite(pitchDeg) || !Double.isFinite(baselinePitchDeg) || !Double.isFinite(thresholdDeg)) {
            return false;
        }
        return Math.abs(pitchDeg - baselinePitchDeg) > Math.abs(thresholdDeg);
    }

    /**
     * Evaluates a list of Limelight {@link LLResultTypes.FiducialResult} detections using the
     * current {@link RobotConstants#IS_RED_ALLIANCE} setting, sorted closest-first by range.
     *
     * @param fiducials raw fiducial list from {@code LLResult.getFiducialResults()}
     * @return immutable list of evaluated {@link HiveCellTarget}s sorted by ascending {@code rangeInches}
     */
    public static List<HiveCellTarget> evaluateFiducials(List<LLResultTypes.FiducialResult> fiducials) {
        return evaluateFiducials(fiducials, RobotConstants.IS_RED_ALLIANCE, null);
    }

    /**
     * Evaluates a list of Limelight {@link LLResultTypes.FiducialResult} detections for the
     * specified alliance, sorted closest-first by range.
     *
     * @param fiducials     raw fiducial list from {@code LLResult.getFiducialResults()}
     * @param isRedAlliance {@code true} for Red alliance filtering, {@code false} for Blue alliance
     * @return immutable list of evaluated {@link HiveCellTarget}s sorted by ascending {@code rangeInches}
     */
    public static List<HiveCellTarget> evaluateFiducials(
            List<LLResultTypes.FiducialResult> fiducials,
            boolean isRedAlliance
    ) {
        return evaluateFiducials(fiducials, isRedAlliance, null);
    }

    /**
     * Evaluates a list of Limelight {@link LLResultTypes.FiducialResult} detections with an
     * optional localized {@link Pose} context, sorted closest-first by range.
     *
     * @param fiducials     raw fiducial list from {@code LLResult.getFiducialResults()}
     * @param isRedAlliance {@code true} for Red alliance filtering, {@code false} for Blue alliance
     * @param robotPose     optional current robot pose (may be {@code null})
     * @return immutable list of evaluated {@link HiveCellTarget}s sorted by ascending {@code rangeInches}
     */
    public static List<HiveCellTarget> evaluateFiducials(
            List<LLResultTypes.FiducialResult> fiducials,
            boolean isRedAlliance,
            Pose robotPose
    ) {
        if (fiducials == null || fiducials.isEmpty()) {
            return Collections.emptyList();
        }

        List<HiveCellTarget> evaluated = new ArrayList<>(fiducials.size());
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            HiveCellTarget target = evaluateFiducial(fiducial, isRedAlliance, robotPose);
            if (target != null) {
                evaluated.add(target);
            }
        }
        Collections.sort(evaluated, BY_RANGE_ASC);
        return Collections.unmodifiableList(evaluated);
    }

    /**
     * Evaluates a single Limelight {@link LLResultTypes.FiducialResult} into a {@link HiveCellTarget},
     * using 3D PnP target pose ({@code getTargetPoseCameraSpace()} / {@code getTargetPoseRobotSpace()})
     * when populated and falling back cleanly to 2D camera geometry ({@code ty}, {@code ta}, {@code skew})
     * when Limelight 3D pose solving is turned off.
     *
     * @param fiducial      single Limelight AprilTag detection
     * @param isRedAlliance {@code true} for Red alliance, {@code false} for Blue alliance
     * @return evaluated {@link HiveCellTarget}, or {@code null} if {@code fiducial} is {@code null}
     */
    public static HiveCellTarget evaluateFiducial(
            LLResultTypes.FiducialResult fiducial,
            boolean isRedAlliance
    ) {
        return evaluateFiducial(fiducial, isRedAlliance, null);
    }

    /**
     * Evaluates a single Limelight {@link LLResultTypes.FiducialResult} into a {@link HiveCellTarget}.
     *
     * @param fiducial      single Limelight AprilTag detection
     * @param isRedAlliance {@code true} for Red alliance, {@code false} for Blue alliance
     * @param robotPose     optional localized robot pose (may be {@code null})
     * @return evaluated {@link HiveCellTarget}, or {@code null} if {@code fiducial} is {@code null}
     */
    public static HiveCellTarget evaluateFiducial(
            LLResultTypes.FiducialResult fiducial,
            boolean isRedAlliance,
            Pose robotPose
    ) {
        if (fiducial == null) {
            return null;
        }

        int tagId = fiducial.getFiducialId();
        double txDeg = sanitizeFinite(fiducial.getTargetXDegrees(), 0.0);
        double tyDeg = sanitizeFinite(fiducial.getTargetYDegrees(), 0.0);
        double skewDeg = wrapDegrees180(sanitizeFinite(fiducial.getSkew(), 0.0));

        Pose3D pose3d = selectValid3DPose(fiducial);
        double rangeInches;
        double pitchDeg;
        double rollDeg;

        if (pose3d != null) {
            rangeInches = computeRangeInches(pose3d.getPosition());
            YawPitchRollAngles orientation = pose3d.getOrientation();
            if (orientation != null) {
                double p = orientation.getPitch(AngleUnit.DEGREES);
                double r = orientation.getRoll(AngleUnit.DEGREES);
                double y = orientation.getYaw(AngleUnit.DEGREES);
                boolean hasOrientation = Math.abs(p) > 1e-6 || Math.abs(r) > 1e-6 || Math.abs(y) > 1e-6;
                pitchDeg = Double.isFinite(p) ? p : Double.NaN;
                rollDeg = (hasOrientation && Double.isFinite(r)) ? wrapDegrees180(r) : skewDeg;
            } else {
                pitchDeg = Double.NaN;
                rollDeg = skewDeg;
            }
        } else {
            rangeInches = estimateFallbackRangeInches(tyDeg, fiducial.getTargetArea(), robotPose);
            pitchDeg = Double.NaN;
            rollDeg = skewDeg;
        }

        boolean tipped = isTipped(pitchDeg);
        double maxRollDeg = Math.abs(sanitizeFinite(RobotConstants.HIVE_MAX_TAG_ROLL_DEG, 25.0));
        double maxRangeIn = Math.max(0.0, sanitizeFinite(RobotConstants.HIVE_MAX_TARGET_RANGE_IN, 120.0));

        boolean rollOk = !Double.isFinite(rollDeg) || Math.abs(rollDeg) <= maxRollDeg;
        boolean rangeOk = Double.isFinite(rangeInches) && rangeInches <= maxRangeIn;
        boolean allianceMatch = matchesAlliance(tagId, isRedAlliance);
        boolean scorable = isHiveTagId(tagId)
                && allianceMatch
                && rollOk
                && !tipped
                && rangeOk;

        return new HiveCellTarget(
                tagId,
                txDeg,
                tyDeg,
                rangeInches,
                pitchDeg,
                rollDeg,
                tipped,
                scorable
        );
    }

    /**
     * Selects the closest scorable {@link HiveCellTarget} from an evaluated target list.
     *
     * @param targets evaluated targets (may be {@code null} or empty)
     * @return closest {@link HiveCellTarget} with {@code scorable == true}, or {@code null} if none
     */
    public static HiveCellTarget bestScorableTarget(List<HiveCellTarget> targets) {
        if (targets == null || targets.isEmpty()) {
            return null;
        }
        HiveCellTarget best = null;
        double bestRange = Double.MAX_VALUE;
        for (HiveCellTarget target : targets) {
            if (target != null && target.scorable) {
                double r = Double.isFinite(target.rangeInches) ? target.rangeInches : Double.MAX_VALUE;
                if (best == null || r < bestRange) {
                    best = target;
                    bestRange = r;
                }
            }
        }
        return best;
    }

    /**
     * Evaluates raw Limelight fiducials and returns the closest scorable {@link HiveCellTarget}.
     *
     * @param fiducials raw fiducial list from {@code LLResult.getFiducialResults()}
     * @return closest scorable {@link HiveCellTarget}, or {@code null} if none
     */
    public static HiveCellTarget bestScorableTargetFromFiducials(List<LLResultTypes.FiducialResult> fiducials) {
        return bestScorableTarget(evaluateFiducials(fiducials, RobotConstants.IS_RED_ALLIANCE));
    }

    /**
     * Returns the physically closest detected {@link HiveCellTarget} regardless of whether it is
     * scorable (used to report tip-over status and human-readable rejection diagnostics on the tag
     * the driver is actively looking at).
     *
     * @param targets evaluated targets (may be {@code null} or empty)
     * @return closest {@link HiveCellTarget}, or {@code null} if {@code targets} is empty
     */
    public static HiveCellTarget nearestTarget(List<HiveCellTarget> targets) {
        if (targets == null || targets.isEmpty()) {
            return null;
        }
        HiveCellTarget nearest = null;
        double bestRange = Double.MAX_VALUE;
        for (HiveCellTarget target : targets) {
            if (target != null) {
                double r = Double.isFinite(target.rangeInches) ? target.rangeInches : Double.MAX_VALUE;
                if (nearest == null || r < bestRange) {
                    nearest = target;
                    bestRange = r;
                }
            }
        }
        return nearest;
    }

    /**
     * Explains clearly why no AprilTag is currently scorable using {@link RobotConstants#IS_RED_ALLIANCE},
     * inspecting the nearest visible tag so drivers immediately see whether a tag was rejected due to
     * wrong alliance, tip-over, excessive roll, out-of-range distance, or non-Hive tag ID.
     *
     * @param targets evaluated targets from the latest frame
     * @return concise diagnostic message explaining why no target is scorable (or confirming scorable status)
     */
    public static String noTargetReason(List<HiveCellTarget> targets) {
        return noTargetReason(targets, RobotConstants.IS_RED_ALLIANCE);
    }

    /**
     * Explains clearly why no AprilTag is currently scorable for the specified alliance.
     *
     * @param targets       evaluated targets from the latest frame
     * @param isRedAlliance {@code true} for Red alliance filter, {@code false} for Blue alliance filter
     * @return concise diagnostic message explaining why no target is scorable (or confirming scorable status)
     */
    public static String noTargetReason(List<HiveCellTarget> targets, boolean isRedAlliance) {
        if (targets == null || targets.isEmpty()) {
            return "No AprilTags in view";
        }

        HiveCellTarget scorable = bestScorableTarget(targets);
        if (scorable != null) {
            return String.format(
                    Locale.US,
                    "Scorable: Tag %d (%s) at %.1f in",
                    scorable.tagId,
                    scorable.getClusterName(),
                    scorable.rangeInches
            );
        }

        HiveCellTarget nearest = nearestTarget(targets);
        if (nearest == null) {
            return "No valid AprilTag pose";
        }

        if (!isHiveTagId(nearest.tagId)) {
            return String.format(
                    Locale.US,
                    "Tag %d is not a BIOBUZZ Hive Cell tag (expected IDs %d-%d)",
                    nearest.tagId,
                    MIN_HIVE_TAG_ID,
                    MAX_HIVE_TAG_ID
            );
        }

        if (!matchesAlliance(nearest.tagId, isRedAlliance)) {
            String tagAlliance = isRedHiveTag(nearest.tagId) ? "RED" : "BLUE";
            String activeAlliance = isRedAlliance ? "RED" : "BLUE";
            return String.format(
                    Locale.US,
                    "Tag %d (%s) is %s alliance (filter is %s)",
                    nearest.tagId,
                    nearest.getClusterName(),
                    tagAlliance,
                    activeAlliance
            );
        }

        double maxRollDeg = Math.abs(sanitizeFinite(RobotConstants.HIVE_MAX_TAG_ROLL_DEG, 25.0));
        if (Double.isFinite(nearest.rollDeg) && Math.abs(nearest.rollDeg) > maxRollDeg) {
            return String.format(
                    Locale.US,
                    "Tag %d (%s): roll %.1f deg exceeds %.1f deg limit (cell upside-down)",
                    nearest.tagId,
                    nearest.getClusterName(),
                    nearest.rollDeg,
                    maxRollDeg
            );
        }

        if (nearest.tipped) {
            return String.format(
                    Locale.US,
                    "Tag %d (%s): cell tipped (pitch %.1f deg vs %.1f deg baseline, max +/-%.1f deg)",
                    nearest.tagId,
                    nearest.getClusterName(),
                    nearest.pitchDeg,
                    RobotConstants.HIVE_BASELINE_PITCH_DEG,
                    Math.abs(RobotConstants.HIVE_TIPPED_THRESHOLD_DEG)
            );
        }

        double maxRangeIn = Math.max(0.0, sanitizeFinite(RobotConstants.HIVE_MAX_TARGET_RANGE_IN, 120.0));
        if (!Double.isFinite(nearest.rangeInches) || nearest.rangeInches > maxRangeIn) {
            return String.format(
                    Locale.US,
                    "Tag %d (%s): range %.1f in exceeds %.1f in max range",
                    nearest.tagId,
                    nearest.getClusterName(),
                    nearest.rangeInches,
                    maxRangeIn
            );
        }

        return String.format(Locale.US, "Tag %d (%s): not scorable", nearest.tagId, nearest.getClusterName());
    }

    private static Pose3D selectValid3DPose(LLResultTypes.FiducialResult fiducial) {
        Pose3D camSpace = fiducial.getTargetPoseCameraSpace();
        if (hasNonZeroPosition(camSpace)) {
            return camSpace;
        }
        Pose3D robotSpace = fiducial.getTargetPoseRobotSpace();
        if (hasNonZeroPosition(robotSpace)) {
            return robotSpace;
        }
        return null;
    }

    private static boolean hasNonZeroPosition(Pose3D pose) {
        if (pose == null || pose.getPosition() == null) {
            return false;
        }
        double rangeIn = computeRangeInches(pose.getPosition());
        return Double.isFinite(rangeIn) && rangeIn >= MIN_VALID_3D_RANGE_IN;
    }

    private static double computeRangeInches(Position pos) {
        if (pos == null) {
            return Double.NaN;
        }
        double scale = (pos.unit != null) ? pos.unit.toInches(1.0) : METERS_TO_INCHES;
        double xIn = pos.x * scale;
        double yIn = pos.y * scale;
        double zIn = pos.z * scale;
        return Math.sqrt(xIn * xIn + yIn * yIn + zIn * zIn);
    }

    private static double estimateFallbackRangeInches(double tyDeg, double targetAreaPct, Pose robotPose) {
        // Primary 2D fallback: camera elevation trigonometry relative to nominal Hive Cell tag height.
        double mountHeightIn = sanitizeFinite(RobotConstants.LIMELIGHT_MOUNT_HEIGHT_IN, 9.0);
        double mountPitchDownDeg = Math.abs(sanitizeFinite(RobotConstants.LIMELIGHT_MOUNT_PITCH_DEG, 20.0));
        double depressionDeg = mountPitchDownDeg - tyDeg;
        double heightDeltaIn = Math.abs(mountHeightIn - APPROX_HIVE_TAG_HEIGHT_IN);

        if (heightDeltaIn >= 1.0 && depressionDeg >= MIN_FALLBACK_DEPRESSION_DEG) {
            double clampedDep = Math.min(MAX_FALLBACK_DEPRESSION_DEG, depressionDeg);
            double trigRange = heightDeltaIn / Math.tan(Math.toRadians(clampedDep));
            if (Double.isFinite(trigRange) && trigRange >= MIN_RANGE_IN) {
                return Math.min(MAX_FALLBACK_RANGE_IN, trigRange);
            }
        }

        // Secondary 2D fallback when tag sits near the camera horizon: inverse square-root of target area %.
        if (Double.isFinite(targetAreaPct) && targetAreaPct > 1e-4) {
            double areaRange = AREA_RANGE_SCALE_IN / Math.sqrt(targetAreaPct);
            return Math.max(MIN_RANGE_IN, Math.min(MAX_FALLBACK_RANGE_IN, areaRange));
        }

        // Final safe fallback when both 3D pose and target area are zeroed.
        if (robotPose != null) {
            return Math.min(MAX_FALLBACK_RANGE_IN, Math.max(MIN_RANGE_IN, RobotConstants.HIVE_MAX_TARGET_RANGE_IN));
        }
        return MAX_FALLBACK_RANGE_IN;
    }

    static double wrapDegrees180(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }
}
