package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;

/**
 * Shared abstract base class for all BioBuzz Autonomous {@link OpMode}s powered by
 * <b>Pedro Pathing 3.0</b>, <b>Ivy 1.1.1</b>, and <b>FTControl Panels</b>.
 *
 * <p>Subclasses only define alliance color, starting {@link Pose}, optional preview {@link Path},
 * and the root Ivy {@link Command} sequence. This base class manages the complete FTC OpMode
 * lifecycle consistently across every Autonomous routine:
 * <ol>
 *   <li>{@link #init()}: Resets the Ivy {@link Scheduler}, sets
 *       {@link RobotConstants#IS_RED_ALLIANCE}, initializes all robot subsystems and Pinpoint
 *       localization at {@link #getStartPose()}, publishes {@link #getPreviewPath()} to the
 *       Panels BIOBUZZ field widget, and forces an immediate field redraw.</li>
 *   <li>{@link #init_loop()}: Continuously updates Pinpoint localization, Limelight Hive Tags
 *       status, and the Panels Field preview while waiting for the driver to press PLAY.</li>
 *   <li>{@link #start()}: Builds and schedules the subclass's root Ivy {@link Command}.</li>
 *   <li>{@link #loop()}: Runs {@link Robot#update()} and ticks {@link Scheduler#execute()}.</li>
 *   <li>{@link #stop()}: Resets the Ivy {@link Scheduler} and calls {@link Robot#stop()}, which
 *       safely stops all mechanisms and persists the robot's ending {@link Pose} to
 *       {@code PanelsPoseStore} for seamless TeleOp pose carry-over.</li>
 * </ol>
 *
 * <p>To create paths visually for any subclass, use the Pedro Pathing Visualizer at
 * {@code https://visualizer.pedropathing.com} (configured for the 144" x 144" FTC field), then paste
 * the exported {@link Pose} and {@link Path} definitions into the {@code // CUSTOMIZE:} sections
 * of your Autonomous OpMode.
 */
public abstract class BaseAutoOpMode extends OpMode {

    /** Shared BioBuzz robot container owning drivetrain, mechanisms, vision, and Panels dashboard. */
    protected Robot robot = new Robot();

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
     * field overlay during {@code init_loop()} before PLAY is pressed.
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
     * null guard on both {@code path} and {@code robot.drive.getFollower()}.
     *
     * <p>If drivetrain or Pinpoint hardware is absent during partial bench testing, this returns an
     * instant no-op command instead of throwing a {@link NullPointerException}, allowing scoring
     * and vision commands to still be tested independently.
     *
     * @param path Pedro Pathing {@link Path} to follow
     * @return Ivy command that follows {@code path}, or a no-op instant command if unavailable
     */
    protected Command followPath(Path path) {
        if (path == null || robot.drive.getFollower() == null) {
            return Commands.instant(() -> {
            });
        }
        return PedroCommands.follow(robot.drive.getFollower(), path);
    }

    @Override
    public void init() {
        Scheduler.reset();
        RobotConstants.IS_RED_ALLIANCE = isRedAlliance();
        robot.initAuto(hardwareMap, telemetry, getStartPose());
        robot.setPlannedPath(getPreviewPath());
        robot.update(true);
    }

    @Override
    public void init_loop() {
        robot.update();
    }

    @Override
    public void start() {
        Command autoCmd = buildAutoCommand();
        if (autoCmd != null) {
            Scheduler.schedule(autoCmd);
        }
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

    @Override
    public void loop() {
        if (autoTrackHiveAfterStart()
                && robot.turret.getControlMode() != org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem.ControlMode.VISION_AIM) {
            robot.aimTurretAtAllianceHive();
        }
        robot.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
    }
}
