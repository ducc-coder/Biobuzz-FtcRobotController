package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.vision.LimelightHiveVisionSubsystem;

/**
 * Primary competition TeleOp OpMode for the BioBuzz FTC robot.
 *
 * <p>Combines physical Driver Station gamepads with FTControl Panels virtual gamepads via
 * {@link org.firstinspires.ftc.teamcode.panels.PanelsDashboard#gamepad1(Gamepad)} and
 * {@link org.firstinspires.ftc.teamcode.panels.PanelsDashboard#gamepad2(Gamepad)}, and runs
 * {@link Robot#update()} each loop to keep Pinpoint localization, Limelight Hive Vision,
 * mechanisms, Panels Field, Graph, Lights, and Telemetry synchronized.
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
 * |                        | D-Pad Up (press)             | Snap Turret to 0 rad (Forward)                        |
 * |                        | D-Pad Left (press)           | Snap Turret to +pi/2 rad (Left)                       |
 * |                        | D-Pad Right (press)          | Snap Turret to -pi/2 rad (Right)                      |
 * |                        | D-Pad Down (press)           | Snap Turret to pi rad (Backward)                      |
 * |                        | A (press)                    | Zero Turret Angle Here (0 rad)                        |
 * |                        | B (press)                    | Emergency Stop All Mechanisms                         |
 * +------------------------+------------------------------+-------------------------------------------------------+
 * </pre>
 */
@TeleOp(name = "Main TeleOp", group = "Competition")
public class MainTeleOp extends OpMode {

    private static final double TRIGGER_THRESHOLD = 0.3;
    private static final double TURRET_STICK_DEADBAND = 0.08;

    private final Robot robot = new Robot();

    // Driver 1 rising-edge states
    private boolean prevG1DpadUp = false;
    private boolean prevG1DpadDown = false;
    private boolean prevG1Y = false;
    private boolean prevG1Options = false;
    private boolean prevG1A = false;
    private boolean prevG1Back = false;

    // Driver 2 rising-edge states
    private boolean prevG2Y = false;
    private boolean prevG2X = false;
    private boolean prevG2DpadUp = false;
    private boolean prevG2DpadLeft = false;
    private boolean prevG2DpadRight = false;
    private boolean prevG2DpadDown = false;
    private boolean prevG2A = false;
    private boolean prevG2B = false;
    private boolean prevG2Back = false;

    private boolean wasVisionAiming = false;
    private boolean hiveAutoTrackEnabled = false;

    @Override
    public void init() {
        robot.initTeleOp(hardwareMap, telemetry);
        resetEdgeStates();
    }

    @Override
    public void init_loop() {
        Gamepad g1 = robot.getDashboard().gamepad1(gamepad1);

        if (g1.dpad_up && !prevG1DpadUp) {
            RobotConstants.IS_RED_ALLIANCE = true;
        } else if (g1.dpad_down && !prevG1DpadDown) {
            RobotConstants.IS_RED_ALLIANCE = false;
        }
        prevG1DpadUp = g1.dpad_up;
        prevG1DpadDown = g1.dpad_down;

        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Alliance (D-Up=RED, D-Dn=BLUE)", RobotConstants.IS_RED_ALLIANCE ? "RED" : "BLUE");
        joined.addData("TeleOp Status", "INIT - Verify Pinpoint, Turret, and Limelight");

        robot.update();
    }

    @Override
    public void start() {
        // Sync edge states on start so buttons held during INIT do not trigger false rising edges.
        Gamepad g1 = robot.getDashboard().gamepad1(gamepad1);
        Gamepad g2 = robot.getDashboard().gamepad2(gamepad2);
        syncEdgeStates(g1, g2);
        wasVisionAiming = false;
        hiveAutoTrackEnabled = RobotConstants.TURRET_AUTO_TRACK_HIVE_ON_START;
    }

    @Override
    public void loop() {
        Gamepad g1 = robot.getDashboard().gamepad1(gamepad1);
        Gamepad g2 = robot.getDashboard().gamepad2(gamepad2);

        boolean autoChaseActive = handleDriver1(g1);
        handleDriver2(g2);

        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Alliance", RobotConstants.IS_RED_ALLIANCE ? "RED" : "BLUE");
        joined.addData("Hive Odometry Track", hiveAutoTrackEnabled);
        joined.addData("Target Hive", robot.getAllianceHiveLabel());
        joined.addData("Auto-Chase Active", autoChaseActive);
        joined.addData("Ready To Shoot", robot.isReadyToShoot());

        syncEdgeStates(g1, g2);
        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    private boolean handleDriver1(Gamepad g1) {
        if (g1.y && !prevG1Y) {
            robot.drive.toggleFieldCentric();
        }
        if ((g1.options && !prevG1Options) || (g1.a && !prevG1A)) {
            robot.drive.resetHeading(0.0);
        }
        if (g1.back && !prevG1Back) {
            robot.getDashboard().clearTrail();
        }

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

    private void handleDriver2(Gamepad g2) {
        // Emergency stop all scoring/collection mechanisms on rising edge of B.
        if (g2.b && !prevG2B) {
            robot.stopAllMechanisms();
            wasVisionAiming = false;
            hiveAutoTrackEnabled = false;
            return;
        }

        // Toggle continuous odometry Hive tracking on rising edge of Back.
        if (g2.back && !prevG2Back) {
            hiveAutoTrackEnabled = !hiveAutoTrackEnabled;
            if (!hiveAutoTrackEnabled) {
                robot.turret.stop();
            }
        }

        // Flywheel speed toggles
        if (g2.y && !prevG2Y) {
            if (robot.flywheel.getPreset() == FlywheelSubsystem.Preset.NORMAL) {
                robot.flywheel.stop();
            } else {
                robot.flywheel.spinUp();
            }
        }
        if (g2.x && !prevG2X) {
            if (robot.flywheel.getPreset() == FlywheelSubsystem.Preset.FAR) {
                robot.flywheel.stop();
            } else {
                robot.flywheel.spinUpFar();
            }
        }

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

        // Turret control (infinite 70T:110T rotation, wrapped to (-pi, pi])
        if (g2.a && !prevG2A) {
            robot.turret.stop();
            robot.turret.zeroHere();
            wasVisionAiming = false;
        } else if (Math.abs(g2.right_stick_x) > TURRET_STICK_DEADBAND) {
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

            if (g2.dpad_up && !prevG2DpadUp) {
                hiveAutoTrackEnabled = false;
                robot.turret.setTargetAngleRad(0.0);
            } else if (g2.dpad_left && !prevG2DpadLeft) {
                hiveAutoTrackEnabled = false;
                robot.turret.setTargetAngleRad(Math.PI / 2.0);
            } else if (g2.dpad_right && !prevG2DpadRight) {
                hiveAutoTrackEnabled = false;
                robot.turret.setTargetAngleRad(-Math.PI / 2.0);
            } else if (g2.dpad_down && !prevG2DpadDown) {
                hiveAutoTrackEnabled = false;
                robot.turret.setTargetAngleRad(Math.PI);
            } else if (hiveAutoTrackEnabled) {
                robot.aimTurretAtAllianceHive();
            } else if (robot.turret.getControlMode() == TurretSubsystem.ControlMode.MANUAL) {
                robot.turret.setManualPower(0.0);
            }
        }
    }

    private void resetEdgeStates() {
        prevG1DpadUp = false;
        prevG1DpadDown = false;
        prevG1Y = false;
        prevG1Options = false;
        prevG1A = false;
        prevG1Back = false;

        prevG2Y = false;
        prevG2X = false;
        prevG2DpadUp = false;
        prevG2DpadLeft = false;
        prevG2DpadRight = false;
        prevG2DpadDown = false;
        prevG2A = false;
        prevG2B = false;
        prevG2Back = false;

        wasVisionAiming = false;
        hiveAutoTrackEnabled = false;
    }

    private void syncEdgeStates(Gamepad g1, Gamepad g2) {
        prevG1DpadUp = g1.dpad_up;
        prevG1DpadDown = g1.dpad_down;
        prevG1Y = g1.y;
        prevG1Options = g1.options;
        prevG1A = g1.a;
        prevG1Back = g1.back;

        prevG2Y = g2.y;
        prevG2X = g2.x;
        prevG2DpadUp = g2.dpad_up;
        prevG2DpadLeft = g2.dpad_left;
        prevG2DpadRight = g2.dpad_right;
        prevG2DpadDown = g2.dpad_down;
        prevG2A = g2.a;
        prevG2B = g2.b;
        prevG2Back = g2.back;
    }
}
