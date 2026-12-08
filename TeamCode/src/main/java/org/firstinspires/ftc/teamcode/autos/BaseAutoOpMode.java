package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Shared abstract base class for all BioBuzz Autonomous OpModes powered by
 * <b>NextFTC v2</b> ({@link NextOpMode}, {@link BulkReadHook}), <b>Pedro Pathing 3.0</b>,
 * <b>Ivy 1.1.1</b>, and <b>FTControl Panels 1.0.20</b>.
 *
 * <p>Subclasses only declare a public constructor taking {@link Robot} (passing it to
 * {@code super(robot)}), annotate with {@code @NextAutonomous}, and implement alliance color,
 * starting {@link Pose}, optional preview {@link Path}, and the root Ivy {@link Command} sequence.
 *
 * <h3>Lifecycle</h3>
 * <ol>
 *   <li><b>Construction &amp; {@code afterConstruction} ({@code INIT})</b>: After subclass field
 *       initializers complete, {@link #AUTO_INIT_HOOK} sets {@link RobotConstants#IS_RED_ALLIANCE},
 *       initializes Pinpoint localization and all mechanisms via {@link Robot#initAuto}, publishes
 *       {@link #getPreviewPath()} to the Panels BIOBUZZ field widget, and forces an immediate redraw.</li>
 *   <li><b>{@link #disabledPeriodic()}</b>: Continuously updates Pinpoint localization, Limelight
 *       Hive Tags, and the Panels Field preview while waiting for PLAY.</li>
 *   <li><b>{@link #start()}</b>: Enables Lynx {@code MANUAL} bulk caching (via {@link BulkReadHook})
 *       and schedules the subclass's root Ivy {@link Command}.</li>
 *   <li><b>{@link #periodic()}</b>: Maintains automatic two-sided odometry Hive aiming when active,
 *       while NextFTC's {@code RobotHook} and {@code SchedulerHook} automatically tick all 6
 *       mechanisms, Panels telemetry, NextFTC WPILOG/NT4 telemetry, and {@code Scheduler.execute()}.</li>
 *   <li><b>{@link #end()}</b>: Calls {@link Robot#stop()} (saving final pose to
 *       {@code PanelsPoseStore} for TeleOp carryover), while NextFTC's {@code SchedulerHook} resets
 *       the Ivy {@code Scheduler} automatically.</li>
 * </ol>
 */
public abstract class BaseAutoOpMode extends NextOpMode {

    /**
     * Runs {@link #initializeAuto()} immediately after the concrete subclass constructor and all
     * subclass field initializers ({@code startPose}, {@code Path}s, etc.) have finished executing.
     */
    private static final OpModeHook AUTO_INIT_HOOK = new OpModeHook() {
        @Override
        public void afterConstruction(NextOpMode opMode) {
            if (opMode instanceof BaseAutoOpMode) {
                ((BaseAutoOpMode) opMode).initializeAuto();
            }
        }
    };

    /** Shared BioBuzz {@code NextRobot} container injected by NextFTC's OpMode scanner. */
    protected final Robot robot;

    /**
     * Constructs this NextFTC Autonomous OpMode with {@link BulkReadHook} enabled for single-round-trip
     * Lynx hub bulk reads every loop.
     *
     * @param robot shared {@link Robot} instance injected by NextFTC
     */
    protected BaseAutoOpMode(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, AUTO_INIT_HOOK);
        this.robot = robot;
    }

    /**
     * Returns whether this Autonomous routine runs on the Red alliance.
     *
     * @return {@code true} for Red alliance, {@code false} for Blue alliance
     */
    protected abstract boolean isRedAlliance();

    /**
     * Returns the robot's starting {@link Pose} on the 144" x 144" BIOBUZZ field (inches, radians).
     *
     * @return non-null starting {@link Pose}
     */
    protected abstract Pose getStartPose();

    /**
     * Returns an optional Pedro Pathing {@link Path} to preview on the FTControl Panels BIOBUZZ
     * field overlay during {@code INIT} before PLAY is pressed.
     *
     * @return planned preview {@link Path}, or {@code null} if no preview overlay is desired
     */
    protected abstract Path getPreviewPath();

    /**
     * Constructs the root Ivy {@link Command} (typically a {@code Groups.sequential(...)} sequence)
     * that will be scheduled once when {@link #start()} is called.
     *
     * @return root Autonomous {@link Command}, or {@code null} for a localization-only no-op auto
     */
    protected abstract Command buildAutoCommand();

    /**
     * Safely wraps {@link PedroCommands#follow(com.pedropathing.follower.Follower, Path)} with a
     * null guard and {@code .requiring(robot.drive)} so NextFTC/Ivy cleanly arbitrates drivetrain
     * ownership.
     *
     * @param path Pedro Pathing {@link Path} to follow
     * @return Ivy command that follows {@code path}, or a no-op instant command if unavailable
     */
    protected Command followPath(Path path) {
        if (path == null || robot.drive.getFollower() == null) {
            return Commands.instant(() -> {
            });
        }
        return PedroCommands.follow(robot.drive.getFollower(), path)
                .requiring(robot.drive);
    }

    /**
     * Whether the turret should continuously track the active alliance Hive using Pinpoint odometry
     * after {@link #start()} whenever Limelight vision aiming is not actively overriding it.
     *
     * @return {@code true} to enable automatic odometry Hive tracking (defaults to
     *         {@link RobotConstants#TURRET_AUTO_TRACK_HIVE_ON_START})
     */
    protected boolean autoTrackHiveAfterStart() {
        return RobotConstants.TURRET_AUTO_TRACK_HIVE_ON_START;
    }

    private void initializeAuto() {
        RobotConstants.IS_RED_ALLIANCE = isRedAlliance();
        robot.initAuto(hardwareMap, telemetry, getStartPose());
        robot.setPlannedPath(getPreviewPath());
        robot.update(true);
    }

    @Override
    public void disabledPeriodic() {
        robot.update();
    }

    @Override
    public void start() {
        Command autoCmd = buildAutoCommand();
        if (autoCmd != null) {
            autoCmd.schedule();
        }
    }

    @Override
    public void periodic() {
        if (autoTrackHiveAfterStart()
                && robot.turret.getControlMode() != TurretSubsystem.ControlMode.VISION_AIM) {
            robot.aimTurretAtAllianceHive();
        }
    }

    @Override
    public void end() {
        robot.stop();
    }
}
