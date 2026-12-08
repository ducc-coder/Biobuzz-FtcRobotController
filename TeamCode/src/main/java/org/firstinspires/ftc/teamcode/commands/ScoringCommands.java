package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.vision.LimelightHiveVisionSubsystem;

import java.util.Objects;

/**
 * Static factory class providing reusable <b>Ivy 1.1.1</b> commands for BIOBUZZ scoring,
 * intaking, transferring, and turret aiming across both Autonomous and TeleOp OpModes.
 *
 * <p>Every factory returns a {@link CommandBuilder} (which implements {@link Command}) with
 * explicit subsystem requirements registered via {@link CommandBuilder#requiring(Object...)} so
 * the Ivy {@code Scheduler} cleanly arbitrates concurrent commands and safely interrupts
 * conflicting actions.
 *
 * <p>All timing and velocity parameters are passed by the caller or read live from
 * {@link RobotConstants} (FTControl Panels Configurables). Look for {@code // CUSTOMIZE:} comments
 * when tuning Autonomous shot durations, intake windows, and spin-up/aim timeouts on the real robot.
 */
public final class ScoringCommands {

    private static final double NANOS_PER_SECOND = 1_000_000_000.0;
    private static final double MILLIS_PER_SECOND = 1_000.0;

    private ScoringCommands() {
        // Static factory class
    }

    /**
     * Immediately commands the flywheel to spin up to the standard scoring velocity
     * ({@link RobotConstants#FLYWHEEL_TARGET_TICKS_PER_SEC}).
     *
     * <p>The command finishes immediately after issuing the setpoint; the flywheel continues
     * holding target velocity in {@code robot.flywheel.periodic()}.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code robot.flywheel}
     */
    public static CommandBuilder spinUpFlywheel(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Tune RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC in FTControl Panels for standard shots.
        return Commands.instant(robot.flywheel::spinUp)
                .requiring(robot.flywheel);
    }

    /**
     * Immediately commands the flywheel to spin up to an explicit target velocity in ticks/sec.
     *
     * <p>Passing {@code <= 0.0} coasts the flywheel to a stop. The command finishes immediately
     * after setting the target velocity.
     *
     * @param robot       initialized {@link Robot} container
     * @param ticksPerSec desired flywheel velocity in encoder ticks per second
     * @return instant Ivy command requiring {@code robot.flywheel}
     */
    public static CommandBuilder spinUpFlywheel(Robot robot, double ticksPerSec) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Match ticksPerSec to your shot distance (see RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC / FLYWHEEL_FAR_TICKS_PER_SEC).
        return Commands.instant(() -> robot.flywheel.setTargetVelocity(ticksPerSec))
                .requiring(robot.flywheel);
    }

    /**
     * Immediately stops the flywheel so it coasts down smoothly under {@code FLOAT} zero-power behavior.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code robot.flywheel}
     */
    public static CommandBuilder stopFlywheel(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        return Commands.instant(robot.flywheel::stop)
                .requiring(robot.flywheel);
    }

    /**
     * Runs the intake inward ({@link RobotConstants#INTAKE_IN_POWER}) for the requested duration
     * in seconds, then stops the intake automatically on natural completion or interruption.
     *
     * @param robot   initialized {@link Robot} container
     * @param seconds duration to run the intake in seconds ({@code <= 0} finishes immediately)
     * @return timed Ivy command requiring {@code robot.intake}
     */
    public static CommandBuilder intakeForSeconds(Robot robot, double seconds) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Tune intake duration seconds for your Autonomous pickup path length and roller speed.
        final long durationNs = toDurationNs(seconds);
        final long[] startTimeNs = new long[1];

        return Command.build()
                .requiring(robot.intake)
                .setStart(() -> {
                    startTimeNs[0] = System.nanoTime();
                    robot.intake.intake();
                })
                .setDone(() -> (System.nanoTime() - startTimeNs[0]) >= durationNs)
                .setEnd(condition -> robot.intake.stop());
    }

    /**
     * Immediately starts the intake inward ({@link RobotConstants#INTAKE_IN_POWER}) and finishes.
     * Pair with {@link #stopIntake(Robot)} or {@link #stopAll(Robot)} later in a sequence.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code robot.intake}
     */
    public static CommandBuilder startIntake(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        return Commands.instant(robot.intake::intake)
                .requiring(robot.intake);
    }

    /**
     * Immediately stops the intake rollers.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code robot.intake}
     */
    public static CommandBuilder stopIntake(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        return Commands.instant(robot.intake::stop)
                .requiring(robot.intake);
    }

    /**
     * Runs the transfer stage forward ({@code robot.transfer.feed()}) for the requested duration
     * in seconds to feed staged game pieces into the flywheel, then stops the transfer on natural
     * completion or interruption.
     *
     * @param robot   initialized {@link Robot} container
     * @param seconds duration to run the transfer feeder in seconds ({@code <= 0} finishes immediately)
     * @return timed Ivy command requiring {@code robot.transfer}
     */
    public static CommandBuilder feedForSeconds(Robot robot, double seconds) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Tune feedSeconds (typically 0.35s-0.80s per piece) to match your transfer roller speed.
        final long durationNs = toDurationNs(seconds);
        final long[] startTimeNs = new long[1];

        return Command.build()
                .requiring(robot.transfer)
                .setStart(() -> {
                    startTimeNs[0] = System.nanoTime();
                    robot.transfer.feed();
                })
                .setDone(() -> (System.nanoTime() - startTimeNs[0]) >= durationNs)
                .setEnd(condition -> robot.transfer.stop());
    }

    /**
     * Immediately stops both the transfer DC motor and the continuous Axon Mini transfer CRServo.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code robot.transfer}
     */
    public static CommandBuilder stopTransfer(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        return Commands.instant(robot.transfer::stop)
                .requiring(robot.transfer);
    }

    /**
     * Commands the turret to rotate to a robot-relative target angle in radians via shortest-arc
     * closed-loop PD+kS control, finishing once {@code robot.turret.isAtTarget()} becomes
     * {@code true}, analog feedback is unavailable, or {@code timeoutSeconds} elapses.
     *
     * <p>Leaves the turret in {@code TARGET_ANGLE} mode after completion so it continues holding
     * its aimed heading during subsequent firing commands.
     *
     * @param robot          initialized {@link Robot} container
     * @param targetAngleRad desired robot-relative turret angle in radians ({@code 0} = forward, {@code +} = CCW)
     * @param timeoutSeconds maximum time to wait for alignment in seconds
     * @return closed-loop turret aim Ivy command requiring {@code robot.turret}
     */
    public static CommandBuilder aimTurretAngle(
            Robot robot,
            double targetAngleRad,
            double timeoutSeconds
    ) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Adjust timeoutSeconds (typically 0.8s-1.5s) based on turret slew speed and TURRET_MAX_POWER.
        final long timeoutNs = toDurationNs(timeoutSeconds);
        final long[] startTimeNs = new long[1];

        return Command.build()
                .requiring(robot.turret)
                .setStart(() -> {
                    startTimeNs[0] = System.nanoTime();
                    robot.turret.setTargetAngleRad(targetAngleRad);
                })
                .setDone(() -> !robot.turret.isFeedbackAvailable()
                        || robot.turret.isAtTarget()
                        || (System.nanoTime() - startTimeNs[0]) >= timeoutNs);
    }

    /**
     * Switches the Limelight 3A to {@link LimelightHiveVisionSubsystem.PipelineMode#APRILTAG_HIVE_TAGS}
     * and visually servos the turret using {@code robot.turret.aimWithVisionTx(robot.vision.getAimTxDeg())}
     * until aligned within {@link RobotConstants#TURRET_TOLERANCE_RAD}, Limelight hardware is
     * absent, or {@code timeoutSeconds} elapses.
     *
     * <p>Stops the turret CRServos in {@code setEnd} so the turret holds still once aligned or timed out.
     *
     * @param robot          initialized {@link Robot} container
     * @param timeoutSeconds maximum time to track and align with the Hive AprilTag in seconds
     * @return vision-aim Ivy command requiring {@code robot.turret} and {@code robot.vision}
     */
    public static CommandBuilder aimTurretAtVisionTarget(Robot robot, double timeoutSeconds) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Tune timeoutSeconds (typically 1.0s-2.0s) and RobotConstants.TURRET_VISION_KP for crisp lock-on.
        final long timeoutNs = toDurationNs(timeoutSeconds);
        final long[] startTimeNs = new long[1];

        return Command.build()
                .requiring(robot.turret, robot.vision)
                .setStart(() -> {
                    startTimeNs[0] = System.nanoTime();
                    robot.vision.setPipelineMode(LimelightHiveVisionSubsystem.PipelineMode.APRILTAG_HIVE_TAGS);
                    robot.turret.aimWithVisionTx(robot.vision.getAimTxDeg());
                })
                .setExecute(() -> robot.turret.aimWithVisionTx(robot.vision.getAimTxDeg()))
                .setDone(() -> !robot.vision.isHardwarePresent()
                        || robot.turret.isAtTarget()
                        || (System.nanoTime() - startTimeNs[0]) >= timeoutNs)
                .setEnd(condition -> robot.turret.stop());
    }

    /**
     * Full coordinated shot sequence:
     * <ol>
     *   <li>Spins up the flywheel to {@code targetTicksPerSec}.</li>
     *   <li>Waits until {@code robot.flywheel.isAtTargetVelocity()} is {@code true}, or until
     *       {@code spinUpTimeoutSeconds} elapses (preventing Autonomous stalls if battery voltage
     *       sags or flywheel encoders are absent during bench testing).</li>
     *   <li>Feeds game pieces via {@link #feedForSeconds(Robot, double)} for {@code feedSeconds},
     *       then stops the transfer.</li>
     *   <li>Drops the flywheel to warm idle ({@link RobotConstants#FLYWHEEL_IDLE_TICKS_PER_SEC})
     *       so follow-up shots spin up rapidly; call {@link #stopFlywheel(Robot)} or
     *       {@link #stopAll(Robot)} at the end of Autonomous to coast the flywheel to a full stop.</li>
     * </ol>
     *
     * @param robot                initialized {@link Robot} container
     * @param targetTicksPerSec    desired flywheel launch velocity in encoder ticks per second
     * @param feedSeconds          duration in seconds to run the transfer feeder into the flywheel
     * @param spinUpTimeoutSeconds maximum seconds to wait for flywheel velocity lock before feeding
     * @return sequential Ivy shot command requiring {@code robot.flywheel} and {@code robot.transfer}
     */
    public static CommandBuilder shootWhenReady(
            Robot robot,
            double targetTicksPerSec,
            double feedSeconds,
            double spinUpTimeoutSeconds
    ) {
        Objects.requireNonNull(robot, "robot must not be null");
        // CUSTOMIZE: Tune targetTicksPerSec, feedSeconds (e.g. 0.5s-1.0s), and spinUpTimeoutSeconds (e.g. 1.2s-2.0s) on your robot.
        CommandBuilder waitForFlywheelOrTimeout = Groups.race(
                Commands.waitUntil(robot.flywheel::isAtTargetVelocity),
                Commands.waitMs(toDurationMs(spinUpTimeoutSeconds))
        );

        CommandBuilder dropFlywheelToIdle = Commands.instant(robot.flywheel::spinIdle)
                .requiring(robot.flywheel);

        return Groups.sequential(
                spinUpFlywheel(robot, targetTicksPerSec),
                waitForFlywheelOrTimeout,
                feedForSeconds(robot, feedSeconds),
                dropFlywheelToIdle
        );
    }

    /**
     * Immediately stops all scoring and collection mechanisms ({@code intake}, {@code transfer},
     * {@code flywheel}, and {@code turret}) without stopping the drivetrain or Limelight.
     *
     * @param robot initialized {@link Robot} container
     * @return instant Ivy command requiring {@code intake}, {@code transfer}, {@code flywheel}, and {@code turret}
     */
    public static CommandBuilder stopAll(Robot robot) {
        Objects.requireNonNull(robot, "robot must not be null");
        return Commands.instant(robot::stopAllMechanisms)
                .requiring(robot.intake, robot.transfer, robot.flywheel, robot.turret);
    }

    private static long toDurationNs(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0.0) {
            return 0L;
        }
        return (long) (seconds * NANOS_PER_SECOND);
    }

    private static double toDurationMs(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0.0) {
            return 0.0;
        }
        return seconds * MILLIS_PER_SECOND;
    }
}
