package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.panels.PanelsDashboard;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.vision.LimelightHiveVisionSubsystem;

/**
 * Top-level BioBuzz robot container that owns and coordinates every physical {@link Subsystem}
 * alongside the unified FTControl {@link PanelsDashboard}.
 *
 * <h3>OpMode Lifecycle Integration</h3>
 * <ol>
 *   <li><b>Init</b>: Call {@link #initTeleOp(HardwareMap, Telemetry)} in TeleOp OpModes (which
 *       automatically restores the carried-over Autonomous pose from {@code PanelsPoseStore} when
 *       enabled) or {@link #initAuto(HardwareMap, Telemetry, Pose)} in Autonomous OpModes with an
 *       explicit starting field {@link Pose}. Both methods construct {@link PanelsDashboard},
 *       initialize every subsystem defensively, and push an immediate {@link #update(boolean) update(true)}
 *       so the robot appears on the Panels Field view during {@code INIT}.</li>
 *   <li><b>Loop</b>: Call {@link #update()} once per OpMode cycle. This runs {@code periodic()} on
 *       all subsystems in a deterministic order (localization &amp; vision first, then mechanisms),
 *       appends all subsystem diagnostics to {@link PanelsDashboard#getTelemetry()}, and flushes
 *       telemetry, lights, loop timing, graphs, and field drawing in a single
 *       {@link PanelsDashboard#update(com.pedropathing.follower.Follower, boolean)} call.</li>
 *   <li><b>Stop</b>: Call {@link #stop()} in {@code OpMode.stop()} to safely stop all scoring
 *       mechanisms, halt the drivetrain (saving the final pose for TeleOp carryover), and stop
 *       Limelight polling.</li>
 * </ol>
 */
public class Robot {

    /** Mecanum drivetrain and Pinpoint localization subsystem backed by Pedro Pathing 3.0. */
    public final DriveSubsystem drive = new DriveSubsystem();

    /** Front game-piece intake roller subsystem (1 REV DcMotorEx). */
    public final IntakeSubsystem intake = new IntakeSubsystem();

    /** Internal transfer/indexer stage (1 REV DcMotorEx + 1 continuous Axon Mini CRServo). */
    public final TransferSubsystem transfer = new TransferSubsystem();

    /** Dual-motor flywheel shooter subsystem (2 REV DcMotorEx motors with velocity PIDF). */
    public final FlywheelSubsystem flywheel = new FlywheelSubsystem();

    /** Infinite 360-degree turret subsystem (2 continuous Axon Max CRServos + 1 AnalogInput). */
    public final TurretSubsystem turret = new TurretSubsystem();

    /** Limelight 3A Hive Vision v2.0.0 detector &amp; BIOBUZZ Hive Tags AprilTag subsystem. */
    public final LimelightHiveVisionSubsystem vision = new LimelightHiveVisionSubsystem();

    private PanelsDashboard dashboard;

    /**
     * Initializes all subsystems and the FTControl {@link PanelsDashboard} for a TeleOp OpMode.
     *
     * <p>{@link DriveSubsystem#init(HardwareMap)} restores the carried-over Autonomous pose from
     * {@code PanelsPoseStore} if enabled, or falls back to {@code PanelsSettings.TELEOP_START_*}.
     * Pushes an immediate forced field redraw via {@link #update(boolean) update(true)}.
     *
     * @param hardwareMap active OpMode hardware map
     * @param telemetry   Driver Station telemetry instance to join with FTControl Panels
     */
    public void initTeleOp(HardwareMap hardwareMap, Telemetry telemetry) {
        this.dashboard = new PanelsDashboard(telemetry);
        drive.init(hardwareMap);
        initMechanismsAndVision(hardwareMap);
        update(true);
    }

    /**
     * Initializes all subsystems and the FTControl {@link PanelsDashboard} for an Autonomous OpMode
     * at the specified field starting {@link Pose}.
     *
     * <p>Pushes an immediate forced field redraw via {@link #update(boolean) update(true)} so drivers
     * can verify robot placement on the Panels Field widget before pressing PLAY.
     *
     * @param hardwareMap active OpMode hardware map
     * @param telemetry   Driver Station telemetry instance to join with FTControl Panels
     * @param startPose   initial robot pose on the field in inches and radians
     */
    public void initAuto(HardwareMap hardwareMap, Telemetry telemetry, Pose startPose) {
        this.dashboard = new PanelsDashboard(telemetry);
        drive.initForAuto(hardwareMap, startPose);
        initMechanismsAndVision(hardwareMap);
        update(true);
    }

    /**
     * Publishes a planned Pedro Pathing {@link Path} to the FTControl Panels Field overlay.
     *
     * @param path planned path to render (pass {@code null} to clear; safely no-ops before init)
     */
    public void setPlannedPath(Path path) {
        if (dashboard != null) {
            dashboard.setPlannedPath(path);
        }
    }

    /**
     * Executes one full robot control-loop update and refreshes {@link PanelsDashboard} at its
     * configured field-drawing cadence.
     */
    public void update() {
        update(false);
    }

    /**
     * Executes one full robot control-loop update across all subsystems and flushes unified
     * telemetry, indicator lights, graphs, and field drawing to {@link PanelsDashboard}.
     *
     * <p>Update order:
     * <ol>
     *   <li>{@code periodic()} on {@link #drive}, {@link #vision}, {@link #intake},
     *       {@link #transfer}, {@link #flywheel}, and {@link #turret}.</li>
     *   <li>{@code addTelemetry(dashboard.getTelemetry())} on every subsystem before
     *       {@link PanelsDashboard#update(com.pedropathing.follower.Follower, boolean)} so all
     *       lines are flushed together in a single {@code joinedTelemetry.update()} packet.</li>
     * </ol>
     *
     * @param forceField {@code true} to force an immediate Panels Field redraw regardless of throttle
     */
    public void update(boolean forceField) {
        drive.periodic();
        vision.periodic();
        intake.periodic();
        transfer.periodic();
        flywheel.periodic();
        turret.periodic();

        if (dashboard != null) {
            Telemetry joinedTelemetry = dashboard.getTelemetry();
            drive.addTelemetry(joinedTelemetry);
            intake.addTelemetry(joinedTelemetry);
            transfer.addTelemetry(joinedTelemetry);
            flywheel.addTelemetry(joinedTelemetry);
            turret.addTelemetry(joinedTelemetry);
            vision.addTelemetry(joinedTelemetry);
            dashboard.update(drive.getFollower(), forceField);
        }
    }

    /**
     * Commands all scoring and collection mechanisms ({@link #intake}, {@link #transfer},
     * {@link #flywheel}, and {@link #turret}) to stop without stopping the drivetrain or Limelight.
     */
    public void stopAllMechanisms() {
        intake.stop();
        transfer.stop();
        flywheel.stop();
        turret.stop();
    }

    /**
     * Safely stops every subsystem on the robot: all mechanisms, the drivetrain (persisting the
     * final localized pose for TeleOp carryover), and Limelight vision polling.
     */
    public void stop() {
        stopAllMechanisms();
        drive.stop();
        vision.stop();
    }

    /**
     * Returns the unified FTControl {@link PanelsDashboard} created during {@code initTeleOp} or
     * {@code initAuto}, or {@code null} if the robot has not yet been initialized.
     *
     * @return active {@link PanelsDashboard}, or {@code null} before init
     */
    public PanelsDashboard getDashboard() {
        return dashboard;
    }

    /**
     * Indicates whether the robot's shooter is ready to launch a game piece.
     *
     * <p>Requires {@link FlywheelSubsystem#isAtTargetVelocity()} to be {@code true}. When the
     * {@link #turret} is operating in {@link TurretSubsystem.ControlMode#TARGET_ANGLE}, also
     * requires {@link TurretSubsystem#isAtTarget()} to be {@code true}.
     *
     * @return {@code true} when flywheel speed (and closed-loop turret angle, if active) are on target
     */
    public boolean isReadyToShoot() {
        if (!flywheel.isAtTargetVelocity()) {
            return false;
        }
        if (turret.getControlMode() == TurretSubsystem.ControlMode.TARGET_ANGLE) {
            return turret.isAtTarget();
        }
        return true;
    }

    /**
     * Switches the Limelight 3A to {@link LimelightHiveVisionSubsystem.PipelineMode#APRILTAG_HIVE_TAGS}
     * and feeds the active scorable Hive Cell horizontal offset {@code txDeg} into
     * {@link TurretSubsystem#aimWithVisionTx(Double)}.
     *
     * <p>Call repeatedly each loop while tracking a Hive AprilTag so fresh vision frames
     * continuously update the turret controller.
     */
    public void aimTurretAtHiveTag() {
        vision.setPipelineMode(LimelightHiveVisionSubsystem.PipelineMode.APRILTAG_HIVE_TAGS);
        turret.aimWithVisionTx(vision.getAimTxDeg());
    }

    /**
     * Aims the {@link #turret} continuously at a 2D field coordinate (such as the alliance BIOBUZZ
     * Hive goal) using the drivetrain's current localized {@link Pose}.
     *
     * @param targetPoint target {@code (x, y)} field coordinate in inches
     */
    public void aimTurretAtFieldPoint(Vector2D targetPoint) {
        turret.aimAtFieldPoint(targetPoint, drive.getPose());
    }

    /** Tracks whether odometry Hive aiming is currently locked to the Top (y >= 72") or Bottom (y < 72") cell. */
    private boolean trackingTopHive = true;

    /**
     * Returns the configured 2D field coordinate (in inches, Pedro Pathing 144" x 144" frame) of
     * the active alliance's BIOBUZZ Hive Cell on the robot's current half of the field
     * ({@code y >= HIVE_SPLIT_Y} selects the Top cell; {@code y < HIVE_SPLIT_Y} selects the Bottom cell,
     * with hysteresis {@link RobotConstants#HIVE_SIDE_HYSTERESIS_IN}).
     *
     * @return alliance Hive Cell {@link Vector2D} for the robot's current field side
     */
    public Vector2D getAllianceHivePosition() {
        updateHiveSideFromPose();
        if (RobotConstants.IS_RED_ALLIANCE) {
            return trackingTopHive
                    ? Vector2D.cartesian(RobotConstants.RED_HIVE_TOP_X, RobotConstants.RED_HIVE_TOP_Y)
                    : Vector2D.cartesian(RobotConstants.RED_HIVE_BOTTOM_X, RobotConstants.RED_HIVE_BOTTOM_Y);
        }
        return trackingTopHive
                ? Vector2D.cartesian(RobotConstants.BLUE_HIVE_TOP_X, RobotConstants.BLUE_HIVE_TOP_Y)
                : Vector2D.cartesian(RobotConstants.BLUE_HIVE_BOTTOM_X, RobotConstants.BLUE_HIVE_BOTTOM_Y);
    }

    /**
     * Returns a short human-readable label for the currently targeted Hive Cell
     * ({@code "RED TOP"}, {@code "RED BOTTOM"}, {@code "BLUE TOP"}, or {@code "BLUE BOTTOM"}).
     *
     * @return active Hive target label for telemetry
     */
    public String getAllianceHiveLabel() {
        updateHiveSideFromPose();
        String alliance = RobotConstants.IS_RED_ALLIANCE ? "RED" : "BLUE";
        return alliance + (trackingTopHive ? " TOP" : " BOTTOM");
    }

    /**
     * Aims the {@link #turret} continuously at the active alliance's BIOBUZZ Hive Cell on the
     * robot's current side of the field using Pinpoint odometry ({@link #drive} pose) and the
     * {@code 70T:110T} analog turret angle feedback.
     */
    public void aimTurretAtAllianceHive() {
        aimTurretAtFieldPoint(getAllianceHivePosition());
    }

    private void updateHiveSideFromPose() {
        Pose pose = drive.getPose();
        if (pose == null) {
            return;
        }
        double splitY = RobotConstants.HIVE_SPLIT_Y;
        double hyst = Math.max(0.0, RobotConstants.HIVE_SIDE_HYSTERESIS_IN);
        if (pose.y() > splitY + hyst) {
            trackingTopHive = true;
        } else if (pose.y() < splitY - hyst) {
            trackingTopHive = false;
        }
    }

    private void initMechanismsAndVision(HardwareMap hardwareMap) {
        Pose initialPose = drive.getPose();
        if (initialPose != null) {
            trackingTopHive = initialPose.y() >= RobotConstants.HIVE_SPLIT_Y;
        }
        intake.init(hardwareMap);
        transfer.init(hardwareMap);
        flywheel.init(hardwareMap);
        turret.init(hardwareMap);
        vision.init(hardwareMap);
    }
}
