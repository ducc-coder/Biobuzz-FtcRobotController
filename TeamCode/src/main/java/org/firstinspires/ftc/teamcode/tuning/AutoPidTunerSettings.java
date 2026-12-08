package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

/**
 * FTControl Panels {@link Configurable} settings for {@code Auto PIDF Tuner}
 * ({@link FlywheelAutoTuner} and {@link TurretAutoTuner}).
 *
 * <p>All values can be live-adjusted in the FTControl Panels web dashboard before pressing
 * <b>A</b> to run an automated tuning sequence.
 */
@Configurable
public class AutoPidTunerSettings {

    // =========================================================================
    // General Safety & Apply Behavior
    // =========================================================================

    /**
     * When {@code true}, Operator must hold Gamepad 1 {@code A} throughout the entire auto-tune;
     * releasing {@code A} immediately stops all actuators and aborts cleanly.
     */
    @Sorter(sort = 0)
    public static boolean REQUIRE_DEADMAN_HOLD = true;

    /**
     * When {@code true}, automatically writes tuned gains into {@code RobotConstants} upon completion
     * so you can immediately test them with {@code Y} (press {@code Back} to revert at any time).
     */
    @Sorter(sort = 1)
    public static boolean AUTO_APPLY_ON_COMPLETE = true;

    // =========================================================================
    // Flywheel Auto-Tuner
    // =========================================================================

    /** Gentle open-loop power [0.15, 0.60] used for initial encoder & direction sanity checks. */
    @Sorter(sort = 2)
    public static double FLYWHEEL_SANITY_POWER = 0.35;

    /** Lower open-loop duty-cycle step used during two-point velocity characterization. */
    @Sorter(sort = 3)
    public static double FLYWHEEL_LOW_STEP_POWER = 0.50;

    /** Upper open-loop duty-cycle step used to measure free speed V_max and time constant tau. */
    @Sorter(sort = 4)
    public static double FLYWHEEL_HIGH_STEP_POWER = 0.90;

    /** Maximum open-loop step dwell time (seconds) waiting for steady-state velocity. */
    @Sorter(sort = 5)
    public static double FLYWHEEL_SETTLE_SEC = 2.0;

    /** Lower closed-loop velocity (ticks/sec) used as the step baseline during kP trials. */
    @Sorter(sort = 6)
    public static double FLYWHEEL_STEP_LOW_TPS = 700.0;

    /** Maximum number of closed-loop kP step trials run by {@link FlywheelAutoTuner}. */
    @Sorter(sort = 7)
    public static int FLYWHEEL_MAX_KP_TRIALS = 5;

    /** Maximum desired step overshoot (%) before bisection reduces candidate kP. */
    @Sorter(sort = 8)
    public static double FLYWHEEL_TARGET_OVERSHOOT_PCT = 5.0;

    /** Warning threshold (%) for left vs. right flywheel steady-state velocity asymmetry. */
    @Sorter(sort = 9)
    public static double FLYWHEEL_MAX_SYMMETRY_DIFF_PCT = 25.0;

    // =========================================================================
    // Turret Auto-Tuner (70T:110T Infinite Rotation)
    // =========================================================================

    /** Maximum CRServo power cap enforced throughout turret auto-tuning and verification. */
    @Sorter(sort = 10)
    public static double TURRET_MAX_TUNE_POWER = 0.45;

    /** Static friction ramp rate (servo power per second) during kS identification. */
    @Sorter(sort = 11)
    public static double TURRET_KS_RAMP_RATE = 0.06;

    /** Maximum servo power allowed during kS breakaway detection before aborting. */
    @Sorter(sort = 12)
    public static double TURRET_KS_MAX_POWER = 0.30;

    /** Angular movement threshold (degrees) confirming turret breakaway during kS ramps. */
    @Sorter(sort = 13)
    public static double TURRET_KS_MOVE_THRESHOLD_DEG = 2.5;

    /** Relay output amplitude (raw CRServo power) during Astrom-Hagglund oscillation. */
    @Sorter(sort = 14)
    public static double TURRET_RELAY_AMPLITUDE = 0.30;

    /** Relay switching hysteresis band (+/- degrees around relay center). */
    @Sorter(sort = 15)
    public static double TURRET_RELAY_HYSTERESIS_DEG = 2.0;

    /** Maximum permitted angular excursion (+/- degrees from start) during turret tuning. */
    @Sorter(sort = 16)
    public static double TURRET_RELAY_SWING_LIMIT_DEG = 75.0;

    /** Total relay oscillation cycles required before solving Ku, Tu, kP, and kD. */
    @Sorter(sort = 17)
    public static int TURRET_RELAY_REQUIRED_CYCLES = 4;

    /** Closed-loop verification step angle (degrees) tested after relay tuning. */
    @Sorter(sort = 18)
    public static double TURRET_VERIFY_STEP_DEG = 60.0;

    /**
     * Builds an immutable {@link FlywheelAutoTuner.Config} snapshot from live Panels settings.
     *
     * @param targetTps desired high scoring velocity in encoder ticks per second
     * @return sanitized {@link FlywheelAutoTuner.Config}
     */
    public static FlywheelAutoTuner.Config buildFlywheelConfig(double targetTps) {
        return new FlywheelAutoTuner.Config(
                FLYWHEEL_SANITY_POWER,
                FLYWHEEL_LOW_STEP_POWER,
                FLYWHEEL_HIGH_STEP_POWER,
                FLYWHEEL_SETTLE_SEC,
                targetTps,
                FLYWHEEL_STEP_LOW_TPS,
                FLYWHEEL_MAX_KP_TRIALS,
                FLYWHEEL_TARGET_OVERSHOOT_PCT,
                FLYWHEEL_MAX_SYMMETRY_DIFF_PCT
        );
    }

    /**
     * Builds an immutable {@link TurretAutoTuner.Config} snapshot from live Panels settings.
     *
     * @param toleranceRad angular settle tolerance in radians (typically {@code RobotConstants.TURRET_TOLERANCE_RAD})
     * @return sanitized {@link TurretAutoTuner.Config}
     */
    public static TurretAutoTuner.Config buildTurretConfig(double toleranceRad) {
        return new TurretAutoTuner.Config(
                TURRET_MAX_TUNE_POWER,
                TURRET_KS_RAMP_RATE,
                TURRET_KS_MAX_POWER,
                Math.toRadians(TURRET_KS_MOVE_THRESHOLD_DEG),
                TURRET_RELAY_AMPLITUDE,
                Math.toRadians(TURRET_RELAY_HYSTERESIS_DEG),
                Math.toRadians(TURRET_RELAY_SWING_LIMIT_DEG),
                TURRET_RELAY_REQUIRED_CYCLES,
                Math.toRadians(TURRET_VERIFY_STEP_DEG),
                toleranceRad
        );
    }
}
