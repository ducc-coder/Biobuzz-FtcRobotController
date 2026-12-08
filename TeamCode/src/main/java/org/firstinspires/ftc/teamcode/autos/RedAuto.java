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
 * Competition starter Autonomous OpMode for the <b>Red Alliance</b> on the 144" x 144" BIOBUZZ
 * field using <b>NextFTC v2</b>, <b>Pedro Pathing 3.0</b>, and <b>Ivy 1.1.1</b>.
 *
 * <h3>Starter Sequence</h3>
 * <ol>
 *   <li>Drive from {@code startPose} to {@code shootPose} while pre-spinning the flywheel.</li>
 *   <li>Lock the turret onto the Red Hive AprilTag via Limelight 3A vision.</li>
 *   <li>Wait for flywheel velocity lock and fire the preloaded game piece(s).</li>
 *   <li>Drive to {@code intakePose} with the intake running, then dwell briefly to secure pickup.</li>
 *   <li>Return to {@code shootPose} while spinning the flywheel back up, re-aim, and fire.</li>
 *   <li>Drive to {@code parkPose} and stop all scoring mechanisms cleanly.</li>
 * </ol>
 *
 * <h3>How to Paste Paths from Pedro Pathing Visualizer</h3>
 * <ol>
 *   <li>Open {@code https://visualizer.pedropathing.com} in your browser and select the 144" x 144"
 *       FTC field coordinate frame ({@code (0, 0)} at bottom-left, {@code +X} right, {@code +Y} up,
 *       heading in degrees CCW from {@code +X}).</li>
 *   <li>Plot your Red alliance waypoints and curves, then copy the generated {@link Pose} coordinates
 *       and {@code line(...)} / {@code curve(...)} builders into the {@code // CUSTOMIZE:} blocks
 *       below.</li>
 *   <li>Press INIT on the Driver Station and open FTControl Panels to verify the rendered preview
 *       path and starting robot pose on the BIOBUZZ field before pressing PLAY.</li>
 * </ol>
 */
@NextAutonomous(name = "Red Auto (BIOBUZZ)", group = "Competition", preselectTeleop = "Main TeleOp")
public class RedAuto extends BaseAutoOpMode {

    public RedAuto(Robot robot) {
        super(robot);
    }

    // CUSTOMIZE: Tune Autonomous shot, spin-up, vision-aim, and intake dwell timings on the robot.
    private static final double SHOT_FEED_SECONDS = 0.70;
    private static final double SPINUP_TIMEOUT_SECONDS = 1.75;
    private static final double VISION_AIM_TIMEOUT_SECONDS = 1.25;
    private static final double INTAKE_SETTLE_SECONDS = 0.45;

    private final PoseFactory p = PoseFactory.degrees();

    // CUSTOMIZE: Paste your Red alliance poses from visualizer.pedropathing.com (x in, y in, heading deg).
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
        return true;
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
                // 2. Aim turret at Red Hive AprilTag and fire preloaded piece(s).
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
