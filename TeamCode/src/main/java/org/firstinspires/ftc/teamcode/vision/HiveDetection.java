package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.hardware.RobotConstants;

import java.util.Locale;

/**
 * Immutable snapshot of a single BIOBUZZ game piece (Pollen or Nectar) detected by the
 * Hive Vision v2.0.0 ({@code hivevision.dev}) neural detector pipeline on a Limelight 3A.
 *
 * <p>Combines raw angular/area measurements from {@link LLResultTypes.DetectorResult} with
 * floor-plane pinhole trigonometry to estimate planar ground distance from the camera lens to
 * the ball's center, and provides direct conversion into Pedro Pathing field coordinates via
 * {@link #toFieldPosition(Pose)}.
 */
public final class HiveDetection {

    /** Minimum downward ray depression angle (degrees below horizon) to guard against divide-by-zero near the horizon. */
    private static final double MIN_DEPRESSION_DEG = 1.0;

    /** Maximum downward ray depression angle (degrees below horizon) to guard against vertical tangent singularity. */
    private static final double MAX_DEPRESSION_DEG = 89.0;

    /** Minimum clamped ground distance in inches. */
    private static final double MIN_GROUND_DISTANCE_IN = 1.0;

    /** Maximum clamped ground distance in inches (exceeds full 144" x 144" FTC field diagonal). */
    private static final double MAX_GROUND_DISTANCE_IN = 200.0;

    /** Minimum vertical drop (camera lens height minus ball center radius) in inches used for floor trigonometry. */
    private static final double MIN_VERTICAL_DROP_IN = 0.5;

    /** Classified game piece type ({@link HivePieceType#YELLOW_POLLEN}, {@link HivePieceType#RED_NECTAR}, etc.). */
    public final HivePieceType type;

    /** Neural detector confidence score in {@code [0.0, 1.0]}. */
    public final double confidence;

    /** Horizontal angular offset from optical axis in degrees ({@code +right}, {@code -left}). */
    public final double txDeg;

    /** Vertical angular offset from optical axis in degrees ({@code +up}, {@code -down}). */
    public final double tyDeg;

    /** Normalized target bounding-box area percentage of the image ({@code 0..100}). */
    public final double ta;

    /** Estimated horizontal ground distance in inches from the Limelight lens projection to the ball center. */
    public final double groundDistanceInches;

    /**
     * Constructs an immutable {@code HiveDetection} with an explicit ground distance estimate.
     *
     * @param type                 classified game piece type (defaults to {@link HivePieceType#UNKNOWN} if {@code null})
     * @param confidence           neural detector confidence score in {@code [0.0, 1.0]}
     * @param txDeg                horizontal offset in degrees ({@code +right})
     * @param tyDeg                vertical offset in degrees ({@code +up})
     * @param ta                   target area percentage
     * @param groundDistanceInches estimated horizontal distance from camera lens to ball center in inches
     */
    public HiveDetection(
            HivePieceType type,
            double confidence,
            double txDeg,
            double tyDeg,
            double ta,
            double groundDistanceInches
    ) {
        this.type = (type != null) ? type : HivePieceType.UNKNOWN;
        this.confidence = sanitizeFinite(confidence, 0.0);
        this.txDeg = sanitizeFinite(txDeg, 0.0);
        this.tyDeg = sanitizeFinite(tyDeg, 0.0);
        this.ta = Math.max(0.0, sanitizeFinite(ta, 0.0));
        this.groundDistanceInches = clamp(
                sanitizeFinite(groundDistanceInches, MAX_GROUND_DISTANCE_IN),
                MIN_GROUND_DISTANCE_IN,
                MAX_GROUND_DISTANCE_IN
        );
    }

    /**
     * Constructs an immutable {@code HiveDetection} and automatically computes
     * {@link #groundDistanceInches} from {@link RobotConstants#LIMELIGHT_MOUNT_HEIGHT_IN},
     * {@link RobotConstants#LIMELIGHT_MOUNT_PITCH_DEG}, {@code tyDeg}, and
     * {@link HivePieceType#getBallRadiusInches()}.
     *
     * @param type       classified game piece type
     * @param confidence neural detector confidence score in {@code [0.0, 1.0]}
     * @param txDeg      horizontal offset in degrees ({@code +right})
     * @param tyDeg      vertical offset in degrees ({@code +up})
     * @param ta         target area percentage
     */
    public HiveDetection(
            HivePieceType type,
            double confidence,
            double txDeg,
            double tyDeg,
            double ta
    ) {
        this(
                type,
                confidence,
                txDeg,
                tyDeg,
                ta,
                estimateGroundDistanceInches(type, tyDeg)
        );
    }

    /**
     * Converts an FTC SDK {@link LLResultTypes.DetectorResult} into a {@link HiveDetection}.
     *
     * @param result Limelight neural detector result entry
     * @return populated {@link HiveDetection}, or {@code null} if {@code result} is {@code null}
     */
    public static HiveDetection fromDetectorResult(LLResultTypes.DetectorResult result) {
        if (result == null) {
            return null;
        }
        HivePieceType pieceType = HivePieceType.fromLabelOrId(
                result.getClassName(),
                result.getClassId()
        );
        return new HiveDetection(
                pieceType,
                result.getConfidence(),
                result.getTargetXDegrees(),
                result.getTargetYDegrees(),
                result.getTargetArea()
        );
    }

    /**
     * Estimates the horizontal floor-plane distance in inches from the Limelight lens to the
     * detected ball's center using camera mounting geometry and ball radius.
     *
     * <p>Sign convention:
     * <ul>
     *   <li>{@link RobotConstants#LIMELIGHT_MOUNT_PITCH_DEG} is the downward tilt angle of the
     *       camera optical axis below horizontal (positive = tilted down toward the floor; if a
     *       negative downward pitch was entered by mistake while camera height exceeds ball radius,
     *       {@code Math.abs} normalizes it to downward tilt).</li>
     *   <li>Limelight {@code tyDeg} is {@code +up} / {@code -down} relative to the optical axis,
     *       so a target lower in the frame ({@code tyDeg < 0}) increases downward depression angle:
     *       {@code depressionDeg = mountPitchDownDeg - tyDeg}.</li>
     *   <li>When {@code tyDeg} approaches or exceeds the horizon ({@code depressionDeg <= 1 deg}),
     *       the angle is safely clamped to {@code [1.0, 89.0]} degrees and the resulting distance
     *       is clamped to {@code [1.0, 200.0]} inches so near-horizon detections never produce
     *       negative, NaN, or infinite distances.</li>
     * </ul>
     *
     * @param pieceType detected piece type (determines ball center height via {@link HivePieceType#getBallRadiusInches()})
     * @param tyDeg     Limelight vertical target offset in degrees ({@code +up})
     * @return clamped horizontal ground distance in inches
     */
    public static double estimateGroundDistanceInches(HivePieceType pieceType, double tyDeg) {
        HivePieceType effectiveType = (pieceType != null) ? pieceType : HivePieceType.UNKNOWN;
        double ballRadiusIn = Math.max(0.0, sanitizeFinite(effectiveType.getBallRadiusInches(), 1.4));
        double mountHeightIn = sanitizeFinite(RobotConstants.LIMELIGHT_MOUNT_HEIGHT_IN, 9.0);
        double verticalDropIn = Math.max(MIN_VERTICAL_DROP_IN, mountHeightIn - ballRadiusIn);

        double mountPitchDownDeg = Math.abs(sanitizeFinite(RobotConstants.LIMELIGHT_MOUNT_PITCH_DEG, 20.0));
        double cleanTyDeg = sanitizeFinite(tyDeg, 0.0);
        double depressionDeg = clamp(
                mountPitchDownDeg - cleanTyDeg,
                MIN_DEPRESSION_DEG,
                MAX_DEPRESSION_DEG
        );

        double distanceIn = verticalDropIn / Math.tan(Math.toRadians(depressionDeg));
        return clamp(distanceIn, MIN_GROUND_DISTANCE_IN, MAX_GROUND_DISTANCE_IN);
    }

    /**
     * Projects this camera-relative game piece detection into global FTC / Pedro Pathing field
     * coordinates (inches) given the robot's localized {@link Pose}.
     *
     * <p>Coordinate transformations in Pedro Pathing's right-handed coordinate frame
     * ({@code +X} forward in body frame, {@code +Y} left in body frame, {@code +heading} CCW):
     * <ol>
     *   <li>Convert Limelight horizontal angle {@code txDeg} ({@code +right}) into right-handed
     *       camera-relative bearing {@code camBearingRad = -Math.toRadians(txDeg)} ({@code +CCW / +left}).</li>
     *   <li>Compute ball offset from the camera lens in robot body axes:
     *       {@code dxCam = groundDistanceInches * cos(camBearingRad)},
     *       {@code dyCam = groundDistanceInches * sin(camBearingRad)}.</li>
     *   <li>Add physical camera mounting offsets from robot rotation center:
     *       {@link RobotConstants#LIMELIGHT_FORWARD_OFFSET_IN} ({@code +forward}) and
     *       {@link RobotConstants#LIMELIGHT_LATERAL_OFFSET_IN} ({@code +left}).</li>
     *   <li>Rotate body-frame offset by {@code robotPose.heading()} and translate by
     *       {@code (robotPose.x(), robotPose.y())}.</li>
     * </ol>
     *
     * @param robotPose current localized robot pose on the field (defaults to {@link Pose#zero()} if {@code null})
     * @return field-space {@link Vector2D} coordinates (in inches) of the detected game piece
     */
    public Vector2D toFieldPosition(Pose robotPose) {
        Pose pose = (robotPose != null) ? robotPose : Pose.zero();

        double camBearingRad = -Math.toRadians(txDeg);
        double robotRelForwardIn = sanitizeFinite(RobotConstants.LIMELIGHT_FORWARD_OFFSET_IN, 0.0)
                + groundDistanceInches * Math.cos(camBearingRad);
        double robotRelLeftIn = sanitizeFinite(RobotConstants.LIMELIGHT_LATERAL_OFFSET_IN, 0.0)
                + groundDistanceInches * Math.sin(camBearingRad);

        double headingRad = sanitizeFinite(pose.heading(), 0.0);
        double cosH = Math.cos(headingRad);
        double sinH = Math.sin(headingRad);

        double fieldX = sanitizeFinite(pose.x(), 0.0)
                + robotRelForwardIn * cosH
                - robotRelLeftIn * sinH;
        double fieldY = sanitizeFinite(pose.y(), 0.0)
                + robotRelForwardIn * sinH
                + robotRelLeftIn * cosH;

        return Vector2D.cartesian(fieldX, fieldY);
    }

    public HivePieceType getType() {
        return type;
    }

    public double getConfidence() {
        return confidence;
    }

    public double getTxDeg() {
        return txDeg;
    }

    public double getTyDeg() {
        return tyDeg;
    }

    public double getTa() {
        return ta;
    }

    public double getGroundDistanceInches() {
        return groundDistanceInches;
    }

    @Override
    public String toString() {
        return String.format(
                Locale.US,
                "HiveDetection{type=%s, conf=%.2f, tx=%.1f deg, ty=%.1f deg, dist=%.1f in}",
                type.name(),
                confidence,
                txDeg,
                tyDeg,
                groundDistanceInches
        );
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
