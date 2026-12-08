package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Gamepad;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.vision.LimelightHiveVisionSubsystem;

/**
 * Primary competition TeleOp OpMode for the BioBuzz FTC robot powered by <b>NextFTC v2</b>
 * ({@link NextOpMode}, {@link BulkReadHook}, {@link CommandGamepad} triggers) and
 * <b>FTControl Panels 1.0.20</b>.
 *
 * <p>Merges physical Driver Station gamepads with FTControl Panels virtual gamepads into backing
 * {@link Gamepad} buffers wrapped by NextFTC {@link CommandGamepad}s, so both physical and browser
 * gamepads trigger declarative NextFTC/Ivy button commands cleanly while NextFTC's {@code RobotHook}
 * and {@code BulkReadHook} handle bulk reads, mechanism {@code periodic()} ticks, and telemetry.
 *
 * <h3>INIT Controls</h3>
 * <ul>
 *   <li><b>Driver 1 D-Pad Up</b>: Set alliance to <b>RED</b> ({@code RobotConstants.IS_RED_ALLIANCE = true})</li>
 *   <li><b>Driver 1 D-Pad Down</b>: Set alliance to <b>BLUE</b> ({@code RobotConstants.IS_RED_ALLIANCE = false})</li>
 * </ul>
 *
 * <h3>Competition Control Map</h3>
 * <pre>
 * +------------------------+------------------------------+-------------------------------------------------------+
 * | Driver                 | Input                        | Action                                                |
 * +------------------------+------------------------------+-------------------------------------------------------+
 * | Driver 1 (Chassis &amp;    | Left Stick Y / X             | Drive Forward/Back &amp; Strafe                           |
 * | Intake &amp; Auto-Chase)   | Right Stick X                | Rotate (Yaw)                                          |
 * |                        | Left Trigger (&gt; 0.3, hold)   | Precision Slow Mode                                   |
 * |                        | Right Bumper (hold)          | Hive Vision Ball Auto-Chase + Intake (fallback drive) |
 * |                        | Right Trigger (&gt; 0.3, hold)  | Intake In                                             |
 * |                        | Left Bumper (hold)           | Outtake / Unjam                                       |
 * |                        | Y (press)                    | Toggle Field-Centric / Robot-Centric Drive            |
 * |                        | Options or A (press)         | Reset Robot Heading to 0 rad                          |
 * |                        | Back (press)                 | Clear FTControl Panels Field Trail                    |
 * +------------------------+------------------------------+-------------------------------------------------------+
 * | Driver 2 (Shooter,     | Y (press)                    | Toggle Flywheel Normal Speed &lt;-&gt; Off                  |
 * | Transfer &amp; Turret)     | X (press)                    | Toggle Flywheel Far-Shot Speed &lt;-&gt; Off                |
 * |                        | Right Trigger (&gt; 0.3, hold)  | Smart Shoot (auto spin-up, feed when at velocity)     |
 * |                        | Right Bumper (hold)          | Manual Transfer Feed Override                         |
 * |                        | Left Bumper (hold)           | Reverse Transfer (clear jam)                          |
 * |                        | Right Stick X (|x| &gt; 0.08)   | Manual Turret Rotation (infinite 360 deg)             |
 * |                        | Left Trigger (&gt; 0.3, hold)   | Limelight Hive Tags Auto-Aim                          |
 * |                        | Back (press)                 | Toggle Odometry Hive Tracking ON &lt;-&gt; OFF              |
 * |                        | D-Pad Up (press)             | Snap Turret to 0 rad (Forward)                        |
 * |                        | D-Pad Left (press)           | Snap Turret to +pi/2 rad (Left)                       |
 * |                        | D-Pad Right (press)          | Snap Turret to -pi/2 rad (Right)                      |
 * |                        | D-Pad Down (press)           | Snap Turret to pi rad (Backward)                      |
 * |                        | A (press)                    | Zero Turret Angle Here (0 rad)                        |
 * |                        | B (press)                    | Emergency Stop All Mechanisms                         |
 * +------------------------+------------------------------+-------------------------------------------------------+
 * </pre>
 */
@NextTeleop(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends NextOpMode {

    private static final double TRIGGER_THRESHOLD = 0.3;
    private static final double TURRET_STICK_DEADBAND = 0.08;

    private final Robot robot;

    // Backing Gamepad snapshots updated each loop from PanelsDashboard combined gamepads so
    // NextFTC CommandGamepad triggers work identically with Driver Station and Panels virtual gamepads.
    private final Gamepad combinedGamepad1 = new Gamepad();
    private final Gamepad combinedGamepad2 = new Gamepad();

    private boolean wasVisionAiming = false;
    private boolean hiveAutoTrackEnabled = false;

    public MainTeleOp(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        robot.initTeleOp(hardwareMap, telemetry);
    }

    @Override
    public void disabledPeriodic() {
        syncCombinedGamepads();

        if (combinedGamepad1.dpad_up) {
            RobotConstants.IS_RED_ALLIANCE = true;
        } else if (combinedGamepad1.dpad_down) {
            RobotConstants.IS_RED_ALLIANCE = false;
        }

        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Alliance (D-Up=RED, D-Dn=BLUE)", RobotConstants.IS_RED_ALLIANCE ? "RED" : "BLUE");
        joined.addData("TeleOp Status", "INIT (NextFTC v2) - Verify Pinpoint, Turret, and Limelight");

        robot.update();
    }

    @Override
    public void start() {
        syncCombinedGamepads();
        wasVisionAiming = false;
        hiveAutoTrackEnabled = RobotConstants.TURRET_AUTO_TRACK_HIVE_ON_START;

        CommandGamepad gp1 = new CommandGamepad(combinedGamepad1);
        CommandGamepad gp2 = new CommandGamepad(combinedGamepad2);

        // ---- Driver 1 Declarative NextFTC Trigger Bindings ----
        gp1.y().onTrue(robot.drive.instant(robot.drive::toggleFieldCentric));

        Trigger g1HeadingReset = gp1.a().or(() -> combinedGamepad1.options);
        g1HeadingReset.onTrue(robot.drive.instant(() -> robot.drive.resetHeading(0.0)));

        gp1.back().onTrue(Commands.instant(() -> robot.getDashboard().clearTrail()));

        // ---- Driver 2 Declarative NextFTC Trigger Bindings ----
        gp2.b().onTrue(Commands.instant(() -> {
            robot.stopAllMechanisms();
            wasVisionAiming = false;
            hiveAutoTrackEnabled = false;
        }));

        gp2.back().onTrue(robot.turret.instant(() -> {
            hiveAutoTrackEnabled = !hiveAutoTrackEnabled;
            if (!hiveAutoTrackEnabled) {
                robot.turret.stop();
            }
        }));

        gp2.y().onTrue(robot.flywheel.instant(() -> {
            if (robot.flywheel.getPreset() == FlywheelSubsystem.Preset.NORMAL) {
                robot.flywheel.stop();
            } else {
                robot.flywheel.spinUp();
            }
        }));

        gp2.x().onTrue(robot.flywheel.instant(() -> {
            if (robot.flywheel.getPreset() == FlywheelSubsystem.Preset.FAR) {
                robot.flywheel.stop();
            } else {
                robot.flywheel.spinUpFar();
            }
        }));

        gp2.a().onTrue(robot.turret.instant(() -> {
            robot.turret.stop();
            robot.turret.zeroHere();
            wasVisionAiming = false;
        }));

        gp2.dpadUp().onTrue(robot.turret.instant(() -> {
            hiveAutoTrackEnabled = false;
            wasVisionAiming = false;
            robot.turret.setTargetAngleRad(0.0);
        }));

        gp2.dpadLeft().onTrue(robot.turret.instant(() -> {
            hiveAutoTrackEnabled = false;
            wasVisionAiming = false;
            robot.turret.setTargetAngleRad(Math.PI / 2.0);
        }));

        gp2.dpadRight().onTrue(robot.turret.instant(() -> {
            hiveAutoTrackEnabled = false;
            wasVisionAiming = false;
            robot.turret.setTargetAngleRad(-Math.PI / 2.0);
        }));

        gp2.dpadDown().onTrue(robot.turret.instant(() -> {
            hiveAutoTrackEnabled = false;
            wasVisionAiming = false;
            robot.turret.setTargetAngleRad(Math.PI);
        }));
    }

    @Override
    public void periodic() {
        syncCombinedGamepads();

        boolean autoChaseActive = handleDriver1Continuous(combinedGamepad1);
        handleDriver2Continuous(combinedGamepad2);

        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Alliance", RobotConstants.IS_RED_ALLIANCE ? "RED" : "BLUE");
        joined.addData("Hive Odometry Track", hiveAutoTrackEnabled);
        joined.addData("Target Hive", robot.getAllianceHiveLabel());
        joined.addData("Auto-Chase Active", autoChaseActive);
        joined.addData("Ready To Shoot", robot.isReadyToShoot());
    }

    @Override
    public void end() {
        robot.stop();
    }

    private void syncCombinedGamepads() {
        combinedGamepad1.copy(robot.getDashboard().gamepad1(gamepad1));
        combinedGamepad2.copy(robot.getDashboard().gamepad2(gamepad2));
    }

    private boolean handleDriver1Continuous(Gamepad g1) {
        boolean slowMode = g1.left_trigger > TRIGGER_THRESHOLD;
        boolean autoChaseActive = false;

        if (g1.right_bumper) {
            robot.vision.setPipelineMode(LimelightHiveVisionSubsystem.PipelineMode.NEURAL_DETECTOR);
            if (robot.vision.getBestGamePiece() != null) {
                DrivePowers chase = robot.vision.computeAutoChasePowers();
                robot.drive.driveRobotCentric(chase.forward(), chase.strafe(), chase.turn());
                autoChaseActive = true;
            } else {
                robot.drive.driveDriverControlled(
                        -g1.left_stick_y,
                        -g1.left_stick_x,
                        -g1.right_stick_x,
                        slowMode
                );
            }
        } else {
            robot.drive.driveDriverControlled(
                    -g1.left_stick_y,
                    -g1.left_stick_x,
                    -g1.right_stick_x,
                    slowMode
            );
        }

        if (g1.left_bumper) {
            robot.intake.outtake();
        } else if (g1.right_bumper || g1.right_trigger > TRIGGER_THRESHOLD) {
            robot.intake.intake();
        } else {
            robot.intake.stop();
        }

        return autoChaseActive;
    }

    private void handleDriver2Continuous(Gamepad g2) {
        // Transfer / Smart Shoot control
        if (g2.left_bumper) {
            robot.transfer.reverse();
        } else if (g2.right_bumper) {
            robot.transfer.feed();
        } else if (g2.right_trigger > TRIGGER_THRESHOLD) {
            if (robot.flywheel.getTargetVelocity() <= 0.0) {
                robot.flywheel.spinUp();
            }
            if (robot.flywheel.isAtTargetVelocity()) {
                robot.transfer.feed();
            } else {
                robot.transfer.stop();
            }
        } else {
            robot.transfer.stop();
        }

        // Continuous turret control (manual override, Limelight Hive Tags aim, or automatic two-sided Hive tracking)
        if (Math.abs(g2.right_stick_x) > TURRET_STICK_DEADBAND) {
            robot.turret.setManualPower(-g2.right_stick_x);
            wasVisionAiming = false;
        } else if (g2.left_trigger > TRIGGER_THRESHOLD) {
            robot.vision.setPipelineMode(LimelightHiveVisionSubsystem.PipelineMode.APRILTAG_HIVE_TAGS);
            if (robot.vision.getBestHiveTarget() != null) {
                robot.aimTurretAtHiveTag();
                wasVisionAiming = true;
            } else if (hiveAutoTrackEnabled) {
                robot.aimTurretAtAllianceHive();
                wasVisionAiming = false;
            } else {
                robot.aimTurretAtHiveTag();
                wasVisionAiming = true;
            }
        } else {
            if (wasVisionAiming) {
                robot.turret.stop();
                wasVisionAiming = false;
            }
            if (hiveAutoTrackEnabled) {
                robot.aimTurretAtAllianceHive();
            } else if (robot.turret.getControlMode() == TurretSubsystem.ControlMode.MANUAL) {
                robot.turret.setManualPower(0.0);
            }
        }
    }
}
