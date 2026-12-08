package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;
import org.firstinspires.ftc.teamcode.panels.PanelsPoseStore;
import org.firstinspires.ftc.teamcode.panels.PanelsSettings;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * Mecanum drivetrain and Pinpoint localization subsystem backed by Pedro Pathing 3.0 {@link Follower}.
 *
 * <p>Wraps {@link Constants#create(HardwareMap)} inside a defensive {@code try/catch} so bench testing
 * a partial robot (for example, testing turret, flywheel, or Limelight without drive motors or the
 * goBILDA Pinpoint odometry computer plugged in) leaves {@link #isHardwarePresent()} as {@code false}
 * and safely no-ops every drive and localization call without throwing {@link NullPointerException}.
 */
public class DriveSubsystem implements Subsystem {

    private Follower follower = null;
    private boolean fieldCentric = true;

    /**
     * Initializes the Pedro Pathing {@link Follower} for TeleOp, restoring the carried-over
     * Autonomous end pose from {@link PanelsPoseStore} when {@link PanelsSettings#CARRY_OVER_AUTO_POSE}
     * is enabled and a saved pose exists, or falling back to {@code PanelsSettings.TELEOP_START_*}.
     *
     * @param hardwareMap active OpMode hardware map
     */
    @Override
    public void init(HardwareMap hardwareMap) {
        this.follower = createFollowerSafely(hardwareMap);
        if (this.follower == null) {
            return;
        }

        Pose carriedPose = PanelsPoseStore.getLastPose();
        Pose startPose;
        if (PanelsSettings.CARRY_OVER_AUTO_POSE && carriedPose != null) {
            startPose = carriedPose;
        } else {
            startPose = new Pose(
                    PanelsSettings.TELEOP_START_X,
                    PanelsSettings.TELEOP_START_Y,
                    Math.toRadians(PanelsSettings.TELEOP_START_HEADING_DEG)
            );
        }
        this.follower.setPose(startPose);
        PanelsPoseStore.save(startPose);
    }

    /**
     * Initializes the Pedro Pathing {@link Follower} for an Autonomous OpMode with an explicit
     * starting field pose.
     *
     * @param hardwareMap active OpMode hardware map
     * @param startPose   initial robot pose on the field in inches and radians (defaults to {@link Pose#zero()} if {@code null})
     */
    public void initForAuto(HardwareMap hardwareMap, Pose startPose) {
        this.follower = createFollowerSafely(hardwareMap);
        if (this.follower == null) {
            return;
        }

        Pose initialPose = (startPose != null) ? startPose : Pose.zero();
        this.follower.setPose(initialPose);
        PanelsPoseStore.save(initialPose);
    }

    /**
     * Returns the underlying Pedro Pathing {@link Follower} for Ivy path commands and Panels field drawing,
     * or {@code null} if drivetrain/localizer hardware is absent.
     *
     * @return initialized {@link Follower}, or {@code null} when {@link #isHardwarePresent()} is {@code false}
     */
    public Follower getFollower() {
        return follower;
    }

    /**
     * Returns the current localized robot {@link Pose} in field coordinates (inches, radians),
     * or {@link Pose#zero()} if hardware is absent.
     *
     * @return non-null current {@link Pose}
     */
    public Pose getPose() {
        if (follower == null) {
            return Pose.zero();
        }
        Pose pose = follower.pose();
        return (pose != null) ? pose : Pose.zero();
    }

    /**
     * Returns the current robot {@link Velocity} (inches/sec and rad/sec),
     * or {@link Velocity#zero()} if hardware is absent.
     *
     * @return non-null current {@link Velocity}
     */
    public Velocity getVelocity() {
        if (follower == null) {
            return Velocity.zero();
        }
        Velocity velocity = follower.velocity();
        return (velocity != null) ? velocity : Velocity.zero();
    }

    /**
     * Overrides the localizer's current field pose and updates {@link PanelsPoseStore}.
     *
     * @param pose new robot pose (ignored if {@code null} or hardware is absent)
     */
    public void setPose(Pose pose) {
        if (follower != null && pose != null) {
            follower.setPose(pose);
            PanelsPoseStore.save(pose);
        }
    }

    /**
     * Resets the robot's localized heading in radians while preserving its current (X, Y) coordinates.
     *
     * @param headingRad new heading in radians
     */
    public void resetHeading(double headingRad) {
        if (follower != null && Double.isFinite(headingRad)) {
            follower.setHeading(headingRad);
            PanelsPoseStore.save(follower.pose());
        }
    }

    /**
     * Enables or disables field-centric translation for {@link #driveDriverControlled}.
     *
     * @param fieldCentric {@code true} for field-centric driving, {@code false} for robot-centric driving
     */
    public void setFieldCentric(boolean fieldCentric) {
        this.fieldCentric = fieldCentric;
    }

    /**
     * Returns whether driver-controlled translation is currently operating in field-centric mode.
     *
     * @return {@code true} if field-centric, {@code false} if robot-centric
     */
    public boolean isFieldCentric() {
        return fieldCentric;
    }

    /**
     * Toggles between field-centric and robot-centric driver control.
     */
    public void toggleFieldCentric() {
        this.fieldCentric = !this.fieldCentric;
    }

    /**
     * Commands manual TeleOp driving from normalized joystick axes (+forward, +left strafe, +CCW turn).
     *
     * <p>Applies {@link RobotConstants#DRIVE_DEADBAND}, selects {@link RobotConstants#DRIVE_SLOW_SCALE}
     * or {@link RobotConstants#DRIVE_NORMAL_SCALE} multiplied by {@link PanelsSettings#DRIVE_SPEED_SCALE},
     * scales yaw by {@link RobotConstants#DRIVE_TURN_SCALE}, and converts to field-centric or
     * robot-centric {@link DrivePowers} before invoking {@link Follower#manual(DrivePowers)}.
     *
     * @param forwardInput forward stick input in [-1.0, 1.0] (+forward)
     * @param strafeInput  strafe stick input in [-1.0, 1.0] (+left)
     * @param turnInput    turn stick input in [-1.0, 1.0] (+counter-clockwise)
     * @param slowMode     {@code true} to apply slow-mode speed scaling
     */
    public void driveDriverControlled(
            double forwardInput,
            double strafeInput,
            double turnInput,
            boolean slowMode
    ) {
        if (follower == null) {
            return;
        }

        double deadband = Math.max(0.0, RobotConstants.DRIVE_DEADBAND);
        double forward = applyDeadband(forwardInput, deadband);
        double strafe = applyDeadband(strafeInput, deadband);
        double turn = applyDeadband(turnInput, deadband);

        double baseScale = slowMode
                ? RobotConstants.DRIVE_SLOW_SCALE
                : RobotConstants.DRIVE_NORMAL_SCALE;
        double speedScale = baseScale * PanelsSettings.DRIVE_SPEED_SCALE;

        double scaledForward = clampPower(forward * speedScale);
        double scaledStrafe = clampPower(strafe * speedScale);
        double scaledTurn = clampPower(turn * speedScale * RobotConstants.DRIVE_TURN_SCALE);

        DrivePowers powers;
        if (fieldCentric) {
            powers = ManualDrive.fieldCentric(
                    scaledForward,
                    scaledStrafe,
                    scaledTurn,
                    getPose().heading()
            );
        } else {
            powers = new DrivePowers(scaledForward, scaledStrafe, scaledTurn);
        }

        follower.manual(powers);
    }

    /**
     * Commands direct robot-centric {@link DrivePowers} without deadband or driver speed scaling
     * (used by vision auto-chase and alignment routines).
     *
     * @param forward robot-centric forward power in [-1.0, 1.0]
     * @param strafe  robot-centric lateral power in [-1.0, 1.0] (+left)
     * @param turn    robot-centric yaw power in [-1.0, 1.0] (+CCW)
     */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        if (follower == null) {
            return;
        }

        DrivePowers powers = new DrivePowers(
                clampPower(forward),
                clampPower(strafe),
                clampPower(turn)
        );
        follower.manual(powers);
    }

    /**
     * Commands the Pedro Pathing {@link Follower} to actively hold the robot's current pose.
     */
    public void holdCurrentPose() {
        if (follower == null) {
            return;
        }
        follower.hold(getPose());
    }

    /**
     * Advances localization and follower path/manual control once per loop.
     */
    @Override
    public void periodic() {
        if (follower != null) {
            follower.update();
        }
    }

    /**
     * Stops all drivetrain motors and persists the final localized pose to {@link PanelsPoseStore}
     * for Autonomous-to-TeleOp pose carryover.
     */
    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            PanelsPoseStore.save(follower.pose());
        }
    }

    /**
     * Publishes drivetrain hardware presence, field-centric status, follower mode, and pose telemetry.
     *
     * @param telemetry Driver Station or joined Panels telemetry sink
     */
    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }
        telemetry.addData("Drive Hardware", isHardwarePresent() ? "OK" : "MISSING");
        telemetry.addData("Field Centric", fieldCentric);
        if (follower != null) {
            Follower.Mode mode = follower.mode();
            Pose pose = getPose();
            telemetry.addData("Drive Mode", mode != null ? mode.name() : "UNKNOWN");
            telemetry.addData(
                    "Drive Pose",
                    String.format(
                            Locale.US,
                            "(%.2f, %.2f, %.1f deg)",
                            pose.x(),
                            pose.y(),
                            Math.toDegrees(pose.heading())
                    )
            );
        }
    }

    @Override
    public boolean isHardwarePresent() {
        return follower != null;
    }

    private static Follower createFollowerSafely(HardwareMap hardwareMap) {
        if (hardwareMap == null) {
            return null;
        }
        try {
            return Constants.create(hardwareMap);
        } catch (Exception e) {
            return null;
        }
    }

    private static double applyDeadband(double input, double deadband) {
        if (!Double.isFinite(input) || Math.abs(input) < deadband) {
            return 0.0;
        }
        return input;
    }

    private static double clampPower(double power) {
        if (!Double.isFinite(power)) {
            return 0.0;
        }
        return Math.max(-1.0, Math.min(1.0, power));
    }
}
