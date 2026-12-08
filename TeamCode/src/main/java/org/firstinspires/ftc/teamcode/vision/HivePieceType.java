package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.hardware.RobotConstants;

import java.util.Locale;

/**
 * Classification of BIOBUZZ game elements recognized by the Hive Vision v2.0.0
 * ({@code hivevision.dev}) neural detector model running on a Limelight 3A.
 *
 * <p>The official Hive Vision v2.0.0 BIOBUZZ detector outputs three object classes:
 * <ul>
 *   <li>Class {@code 0} ({@code "yellow_pollen"}) &mdash; neutral yellow Pollen ball scored by either alliance</li>
 *   <li>Class {@code 1} ({@code "red_nectar"}) &mdash; Red alliance Nectar ball</li>
 *   <li>Class {@code 2} ({@code "blue_nectar"}) &mdash; Blue alliance Nectar ball</li>
 * </ul>
 */
public enum HivePieceType {

    /** Neutral yellow Pollen game element (Hive Vision v2.0.0 class ID {@code 0}, label {@code "yellow_pollen"}). */
    YELLOW_POLLEN("yellow_pollen", 0),

    /** Red alliance Nectar game element (Hive Vision v2.0.0 class ID {@code 1}, label {@code "red_nectar"}). */
    RED_NECTAR("red_nectar", 1),

    /** Blue alliance Nectar game element (Hive Vision v2.0.0 class ID {@code 2}, label {@code "blue_nectar"}). */
    BLUE_NECTAR("blue_nectar", 2),

    /** Unrecognized or custom detector class outside the standard Hive Vision v2.0.0 label set. */
    UNKNOWN("unknown", -1);

    private final String label;
    private final int defaultClassId;

    HivePieceType(String label, int defaultClassId) {
        this.label = label;
        this.defaultClassId = defaultClassId;
    }

    /**
     * Resolves a {@link HivePieceType} from a Limelight {@code DetectorResult}'s class label or
     * numeric class index according to the Hive Vision v2.0.0 neural network specification.
     *
     * <p>When a non-empty {@code className} is provided by the Limelight labels file, case-insensitive
     * label matching takes precedence ({@code "yellow_pollen"}, {@code "red_nectar"},
     * {@code "blue_nectar"}, including hyphen/space variants). If {@code className} is {@code null},
     * blank, or a numeric/generic placeholder (such as when a {@code .tflite} model is uploaded
     * without its companion {@code .txt} label map), resolution falls back to {@code classId}
     * ({@code 0 -> YELLOW_POLLEN}, {@code 1 -> RED_NECTAR}, {@code 2 -> BLUE_NECTAR}).
     *
     * @param className class name reported by {@code DetectorResult.getClassName()} (may be {@code null} or empty)
     * @param classId   zero-based class index reported by {@code DetectorResult.getClassId()}
     * @return matched {@link HivePieceType}, or {@link #UNKNOWN} if neither label nor ID matches
     */
    public static HivePieceType fromLabelOrId(String className, int classId) {
        if (className != null) {
            String normalized = className.trim()
                    .toLowerCase(Locale.US)
                    .replace('-', '_')
                    .replace(' ', '_');

            if (!normalized.isEmpty()) {
                if ("yellow_pollen".equals(normalized)
                        || normalized.contains("pollen")
                        || "yellow".equals(normalized)) {
                    return YELLOW_POLLEN;
                }
                if ("red_nectar".equals(normalized)
                        || (normalized.contains("red") && normalized.contains("nectar"))
                        || "red".equals(normalized)) {
                    return RED_NECTAR;
                }
                if ("blue_nectar".equals(normalized)
                        || (normalized.contains("blue") && normalized.contains("nectar"))
                        || "blue".equals(normalized)) {
                    return BLUE_NECTAR;
                }
                if ("unknown".equals(normalized)) {
                    return UNKNOWN;
                }
                // Only fall through to classId if className looks like an unlabeled index placeholder
                // (e.g. "0", "1", "2", "class_0", "class0", "item_0").
                if (!isGenericIndexPlaceholder(normalized)) {
                    return UNKNOWN;
                }
            }
        }

        switch (classId) {
            case 0:
                return YELLOW_POLLEN;
            case 1:
                return RED_NECTAR;
            case 2:
                return BLUE_NECTAR;
            default:
                return UNKNOWN;
        }
    }

    /**
     * Returns the physical ball radius (center height above the floor tile) in inches for
     * planar camera-to-ball distance trigonometry.
     *
     * <p>Returns {@link RobotConstants#POLLEN_RADIUS_IN} for {@link #YELLOW_POLLEN} (and safe fallback
     * for {@link #UNKNOWN}), and {@link RobotConstants#NECTAR_RADIUS_IN} for {@link #RED_NECTAR} and
     * {@link #BLUE_NECTAR}.
     *
     * @return game element radius in inches
     */
    public double getBallRadiusInches() {
        switch (this) {
            case RED_NECTAR:
            case BLUE_NECTAR:
                return RobotConstants.NECTAR_RADIUS_IN;
            case YELLOW_POLLEN:
            case UNKNOWN:
            default:
                return RobotConstants.POLLEN_RADIUS_IN;
        }
    }

    /**
     * Returns the canonical Hive Vision v2.0.0 class label string.
     *
     * @return canonical snake_case class label
     */
    public String getLabel() {
        return label;
    }

    /**
     * Returns the canonical Hive Vision v2.0.0 class index ({@code 0}, {@code 1}, {@code 2}, or {@code -1}).
     *
     * @return zero-based class ID, or {@code -1} for {@link #UNKNOWN}
     */
    public int getDefaultClassId() {
        return defaultClassId;
    }

    /**
     * Returns {@code true} if this piece is neutral yellow Pollen.
     *
     * @return {@code true} when {@link #YELLOW_POLLEN}
     */
    public boolean isPollen() {
        return this == YELLOW_POLLEN;
    }

    /**
     * Returns {@code true} if this piece is either Red or Blue Nectar.
     *
     * @return {@code true} when {@link #RED_NECTAR} or {@link #BLUE_NECTAR}
     */
    public boolean isNectar() {
        return this == RED_NECTAR || this == BLUE_NECTAR;
    }

    /**
     * Returns {@code true} if this game piece is legal/scorable for the specified alliance
     * (neutral {@link #YELLOW_POLLEN} or alliance-matching Nectar).
     *
     * @param isRedAlliance {@code true} for Red alliance, {@code false} for Blue alliance
     * @return {@code true} if legal for the given alliance
     */
    public boolean isLegalForAlliance(boolean isRedAlliance) {
        if (this == YELLOW_POLLEN) {
            return true;
        }
        if (this == RED_NECTAR) {
            return isRedAlliance;
        }
        if (this == BLUE_NECTAR) {
            return !isRedAlliance;
        }
        return false;
    }

    private static boolean isGenericIndexPlaceholder(String normalized) {
        if (normalized.startsWith("class_")) {
            return isDigitsOnly(normalized.substring("class_".length()));
        }
        if (normalized.startsWith("class")) {
            return isDigitsOnly(normalized.substring("class".length()));
        }
        if (normalized.startsWith("item_")) {
            return isDigitsOnly(normalized.substring("item_".length()));
        }
        return isDigitsOnly(normalized);
    }

    private static boolean isDigitsOnly(String s) {
        if (s == null || s.isEmpty()) {
            return false;
        }
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c < '0' || c > '9') {
                return false;
            }
        }
        return true;
    }
}
