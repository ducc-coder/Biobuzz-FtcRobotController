package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import dev.nextftc.robot.opmode.NextAutonomous;

import org.firstinspires.ftc.teamcode.commands.ScoringCommands;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;

/**
 * Competition starter Autonomous OpMode for the <b>Blue Alliance</b> on the 144" x 144" BIOBUZZ
 * field using <b>NextFTC v2</b>, <b>Pedro Pathing 3.0</b>, and <b>Ivy 1.1.1</b>.
 *
 * <p>All poses are mirrored cleanly from {@link RedAuto} across the field centerline
 * ({@code x = 72.0"}) using Pedro Pathing 3's {@link PoseFactory} ({@code x -> 144.0 - x} and
 * {@code heading -> pi - heading}), so keeping {@link RedAuto} and {@link BlueAuto} in sync only
 * requires copying the Red waypoint numbers below.
 *
 * <h3>Starter Sequence</h3>
 * <ol>
 *   <li>Drive from {@code startPose} to {@code shootPose} while pre-spinning the flywheel.</li>
 *   <li>Lock the turret onto the Blue Hive AprilTag via Limelight 3A vision.</li>
 *   <li>Wait for flywheel velocity lock and fire the preloaded game piece(s).</li>
 *   <li>Drive to {@code intakePose} with the intake running, then dwell briefly to secure pickup.</li>
 *   <li>Return to {@code shootPose} while spinning the flywheel back up, re-aim, and fire.</li>
 *   <li>Drive to {@code parkPose} and stop all scoring mechanisms cleanly.</li>
 * </ol>
 *
 * <h3>How to Paste Paths from Pedro Pathing Visualizer</h3>
 * <ol>
 *   <li>Open {@code https://visualizer.pedropathing.com} in your browser and design your paths on
 *       the 144" x 144" FTC field.</li>
 *   <li>If you design on the Red side, keep the mirrored {@link PoseFactory} below and paste the
 *       same Red coordinates used in {@link RedAuto}.</li>
 *   <li>If you design directly on the Blue side (or if your field symmetry mirrors across
 *       {@code y = 72.0"} instead of {@code x = 72.0"}), replace the {@link PoseFactory} pipeline
 *       with {@code PoseFactory.degrees()} and paste your exact Blue coordinates directly.</li>
 * </ol>
 */
@NextAutonomous(name = "Blue Auto (BIOBUZZ)", group = "Competition", preselectTeleop = "Main TeleOp")
public class BlueAuto extends BaseAutoOpMode {

    public BlueAuto(Robot robot) {
        super(robot);
    }

    private static final double FIELD_SIZE_IN = 144.0;

    // CUSTOMIZE: Tune Autonomous shot, spin-up, vision-aim, and intake dwell timings on the robot.
    private static final double SHOT_FEED_SECONDS = 0.70;
    private static final double SPINUP_TIMEOUT_SECONDS = 1.75;
    private static final double VISION_AIM_TIMEOUT_SECONDS = 1.25;
    private static final double INTAKE_SETTLE_SECONDS = 0.45;

    /**
     * Pedro Pathing 3 {@link PoseFactory} that mirrors Red-side coordinates across the vertical
     * centerline ({@code x = 72.0"}):
     * <ul>
     *   <li>{@code x' = 144.0 - x}</li>
     *   <li>{@code y' = y}</li>
     *   <li>{@code heading' = 180 deg - heading} (in radians: {@code Math.PI - headingRad})</li>
     * </ul>
     *
     * <p>// CUSTOMIZE: If you prefer entering explicit Blue coordinates directly from
     * visualizer.pedropathing.com, switch this to {@code PoseFactory.degrees()} and update the
     * poses below. For Y-axis mirroring across {@code y = 72.0"}, use
     * {@code PoseFactory.degrees().mirrorY(72.0).mapHeading(h -> -h)}.
     */
    private final PoseFactory p = PoseFactory.degrees()
            .mapX(x -> FIELD_SIZE_IN - x)
            .mapHeading(headingRad -> Math.PI - headingRad);

    // CUSTOMIZE: Red-side coordinates automatically mirrored onto the Blue side by PoseFactory `p`:
    //   startPose  -> (135.0, 48.0, 180.0 deg)
    //   shootPose  -> ( 96.0, 48.0, 180.0 deg)
    //   intakePose -> ( 80.0, 24.0, 225.0 deg)
    //   parkPose   -> ( 84.0, 60.0, 180.0 deg)
    private final Pose startPose = p.of(9.0, 48.0, 0.0);
    private final Pose shootPose = p.of(48.0, 48.0, 0.0);
    private final Pose intakePose = p.of(64.0, 24.0, -45.0);
    private final Pose parkPose = p.of(60.0, 60.0, 0.0);

    // CUSTOMIZE: Replace line(...) segments with curve(...) or through(...) paths exported from visualizer.pedropathing.com.
    private final Path toShootPath = line(startPose, shootPose).linear(startPose, shootPose);
    private final Path toIntakePath = line(shootPose, intakePose).linear(shootPose, intakePose);
    private final Path returnToShootPath = line(intakePose, shootPose).linear(intakePose, shootPose);
    private final Path toParkPath = line(shootPose, parkPose).linear(shootPose, parkPose);

    @Override
    protected boolean isRedAlliance() {
        return false;
    }

    @Override
    protected Pose getStartPose() {
        return startPose;
    }

    @Override
    protected Path getPreviewPath() {
        return path(toShootPath, toIntakePath, returnToShootPath, toParkPath);
    }

    @Override
    protected Command buildAutoCommand() {
        // CUSTOMIZE: Adjust the sequence below (e.g. swap aimTurretAtVisionTarget for aimTurretAngle
        // if shooting from a fixed turret angle, or add additional intake/shoot cycles).
        return Groups.sequential(
                // 1. Drive to shooting pose while pre-spinning the flywheel.
                Groups.parallel(
                        followPath(toShootPath),
                        ScoringCommands.spinUpFlywheel(robot)
                ),
                // 2. Aim turret at Blue Hive AprilTag and fire preloaded piece(s).
                ScoringCommands.aimTurretAtVisionTarget(robot, VISION_AIM_TIMEOUT_SECONDS),
                ScoringCommands.shootWhenReady(
                        robot,
                        RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC,
                        SHOT_FEED_SECONDS,
                        SPINUP_TIMEOUT_SECONDS
                ),
                // 3. Drive to intake pose with intake rollers running, then dwell briefly.
                Groups.parallel(
                        followPath(toIntakePath),
                        ScoringCommands.startIntake(robot)
                ),
                ScoringCommands.intakeForSeconds(robot, INTAKE_SETTLE_SECONDS),
                // 4. Return to shoot pose while spinning flywheel back up from warm idle.
                Groups.parallel(
                        followPath(returnToShootPath),
                        ScoringCommands.spinUpFlywheel(robot)
                ),
                ScoringCommands.aimTurretAtVisionTarget(robot, VISION_AIM_TIMEOUT_SECONDS),
                ScoringCommands.shootWhenReady(
                        robot,
                        RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC,
                        SHOT_FEED_SECONDS,
                        SPINUP_TIMEOUT_SECONDS
                ),
                // 5. Park and cleanly stop all mechanisms.
                followPath(toParkPath),
                ScoringCommands.stopAll(robot)
        );
    }
}
