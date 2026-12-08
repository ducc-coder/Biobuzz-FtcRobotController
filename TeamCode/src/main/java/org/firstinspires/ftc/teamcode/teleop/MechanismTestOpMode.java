package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Gamepad;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.vision.HiveDetection;
import org.firstinspires.ftc.teamcode.vision.LimelightHiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.vision.hivetags.HiveTagRules;

import java.util.Locale;

/**
 * Hardware bring-up and calibration utility OpMode powered by <b>NextFTC v2</b>
 * ({@link NextOpMode}, {@link BulkReadHook}, {@link CommandGamepad}) for testing <b>one mechanism
 * at a time</b> during build season.
 *
 * <h3>Controls (Gamepad 1 / Panels Virtual Gamepad 1)</h3>
 * <ul>
 *   <li><b>D-Pad Left / Right</b>: Cycle active test mode (automatically stops all mechanisms for safety)</li>
 *   <li><b>B</b>: Stop all mechanisms immediately in any mode</li>
 *   <li><b>Mode 1 — {@link TestMode#INTAKE_MOTOR}</b>: Left Stick Y drives {@code intake.setPower(...)}</li>
 *   <li><b>Mode 2 — {@link TestMode#TRANSFER_MOTOR_ONLY}</b>: Left Stick Y drives transfer motor only (servo 0)</li>
 *   <li><b>Mode 3 — {@link TestMode#TRANSFER_SERVO_ONLY}</b>: Left Stick Y drives Axon Mini CRServo only (motor 0)</li>
 *   <li><b>Mode 4 — {@link TestMode#TRANSFER_COMBINED}</b>: Left Stick Y drives transfer motor + Axon Mini together</li>
 *   <li><b>Mode 5 — {@link TestMode#FLYWHEEL_OPEN_LOOP_AND_PID}</b>: Left Stick Y (up) commands custom velocity target,
 *       or press <b>A</b> to toggle {@link RobotConstants#FLYWHEEL_TARGET_TICKS_PER_SEC}</li>
 *   <li><b>Mode 6 — {@link TestMode#TURRET_MANUAL_AND_ANALOG_CAL}</b>: Right Stick X spins both Axon Max CRServos,
 *       <b>A</b> calls {@code turret.zeroHere()}, <b>X</b> tests shortest-arc target {@code 0 rad},
 *       <b>Y</b> tests shortest-arc target {@code pi rad}</li>
 *   <li><b>Mode 7 — {@link TestMode#LIMELIGHT_HIVE_VISION}</b>: <b>A</b> toggles Pipeline 0 (Neural Detector)
 *       and Pipeline 1 (AprilTag Hive Tags)</li>
 * </ul>
 */
@NextTeleop(name = "Mechanism Hardware Test", group = "Test")
public class MechanismTestOpMode extends NextOpMode {

    /** Isolated single-mechanism hardware test modes cycled with D-Pad Left / Right. */
    public enum TestMode {
        INTAKE_MOTOR("Left Stick Y: drive intake motor"),
        TRANSFER_MOTOR_ONLY("Left Stick Y: drive transfer motor ONLY (servo = 0)"),
        TRANSFER_SERVO_ONLY("Left Stick Y: drive Axon Mini CRServo ONLY (motor = 0)"),
        TRANSFER_COMBINED("Left Stick Y: drive transfer motor + Axon Mini together"),
        FLYWHEEL_OPEN_LOOP_AND_PID("Left Stick Y (up): velocity target | A: toggle FLYWHEEL_TARGET | B: stop"),
        TURRET_MANUAL_AND_ANALOG_CAL("Right Stick X: spin servos | A: zeroHere | X: 0 rad | Y: pi rad | B: stop"),
        LIMELIGHT_HIVE_VISION("A: toggle Pipeline 0 (Neural) <-> Pipeline 1 (AprilTag Hive Tags)");

        final String hint;

        TestMode(String hint) {
            this.hint = hint;
        }
    }

    private static final double STICK_DEADBAND = 0.08;

    private final Robot robot;
    private final TestMode[] modes = TestMode.values();
    private final Gamepad combinedGamepad1 = new Gamepad();

    private int modeIndex = 0;
    private boolean flywheelPresetActive = false;

    public MechanismTestOpMode(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        robot.initTeleOp(hardwareMap, telemetry);
    }

    @Override
    public void disabledPeriodic() {
        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Test Mode", formatModeHeader(modes[modeIndex]));
        joined.addData("Test Hint", modes[modeIndex].hint);
        robot.update();
    }

    @Override
    public void start() {
        syncCombinedGamepad();
        CommandGamepad gp1 = new CommandGamepad(combinedGamepad1);

        gp1.dpadRight().onTrue(Commands.instant(() -> switchMode((modeIndex + 1) % modes.length)));
        gp1.dpadLeft().onTrue(Commands.instant(() -> switchMode((modeIndex - 1 + modes.length) % modes.length)));
        gp1.b().onTrue(Commands.instant(() -> {
            robot.stopAllMechanisms();
            flywheelPresetActive = false;
        }));

        gp1.a().onTrue(Commands.instant(() -> {
            TestMode active = modes[modeIndex];
            if (active == TestMode.FLYWHEEL_OPEN_LOOP_AND_PID) {
                flywheelPresetActive = !flywheelPresetActive;
                if (flywheelPresetActive) {
                    robot.flywheel.spinUp();
                } else {
                    robot.flywheel.stop();
                }
            } else if (active == TestMode.TURRET_MANUAL_AND_ANALOG_CAL) {
                robot.turret.stop();
                robot.turret.zeroHere();
            } else if (active == TestMode.LIMELIGHT_HIVE_VISION) {
                LimelightHiveVisionSubsystem.PipelineMode next =
                        (robot.vision.getPipelineMode() == LimelightHiveVisionSubsystem.PipelineMode.NEURAL_DETECTOR)
                                ? LimelightHiveVisionSubsystem.PipelineMode.APRILTAG_HIVE_TAGS
                                : LimelightHiveVisionSubsystem.PipelineMode.NEURAL_DETECTOR;
                robot.vision.setPipelineMode(next);
            }
        }));

        gp1.x().onTrue(Commands.instant(() -> {
            if (modes[modeIndex] == TestMode.TURRET_MANUAL_AND_ANALOG_CAL) {
                robot.turret.setTargetAngleRad(0.0);
            }
        }));

        gp1.y().onTrue(Commands.instant(() -> {
            if (modes[modeIndex] == TestMode.TURRET_MANUAL_AND_ANALOG_CAL) {
                robot.turret.setTargetAngleRad(Math.PI);
            }
        }));
    }

    @Override
    public void periodic() {
        syncCombinedGamepad();

        TestMode activeMode = modes[modeIndex];
        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Test Mode (D-Pad L/R)", formatModeHeader(activeMode));
        joined.addData("Controls", activeMode.hint);

        double leftY = applyDeadband(-combinedGamepad1.left_stick_y, STICK_DEADBAND);
        double rightX = applyDeadband(-combinedGamepad1.right_stick_x, STICK_DEADBAND);

        switch (activeMode) {
            case INTAKE_MOTOR:
                robot.intake.setPower(leftY);
                joined.addData("Test Command", String.format(Locale.US, "Intake Power = %.2f", leftY));
                break;

            case TRANSFER_MOTOR_ONLY:
                robot.transfer.setPowers(leftY, 0.0);
                joined.addData("Test Command", String.format(Locale.US, "Transfer Motor = %.2f, Servo = 0.00", leftY));
                break;

            case TRANSFER_SERVO_ONLY:
                robot.transfer.setPowers(0.0, leftY);
                joined.addData("Test Command", String.format(Locale.US, "Transfer Motor = 0.00, Servo = %.2f", leftY));
                break;

            case TRANSFER_COMBINED:
                robot.transfer.setPowers(leftY, leftY);
                joined.addData("Test Command", String.format(Locale.US, "Transfer Motor & Servo = %.2f", leftY));
                break;

            case FLYWHEEL_OPEN_LOOP_AND_PID:
                handleFlywheelTest(leftY, joined);
                break;

            case TURRET_MANUAL_AND_ANALOG_CAL:
                handleTurretTest(rightX, joined);
                break;

            case LIMELIGHT_HIVE_VISION:
                handleVisionTest(joined);
                break;
        }
    }

    @Override
    public void end() {
        robot.stop();
    }

    private void syncCombinedGamepad() {
        combinedGamepad1.copy(robot.getDashboard().gamepad1(gamepad1));
    }

    private void switchMode(int nextIndex) {
        robot.stopAllMechanisms();
        flywheelPresetActive = false;
        modeIndex = nextIndex;
    }

    private void handleFlywheelTest(double leftY, Telemetry joined) {
        if (Math.abs(leftY) > 0.0) {
            flywheelPresetActive = false;
            if (leftY > 0.0) {
                double maxTestTps = Math.max(
                        RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC,
                        RobotConstants.FLYWHEEL_FAR_TICKS_PER_SEC
                );
                robot.flywheel.setTargetVelocity(leftY * maxTestTps);
            } else {
                robot.flywheel.stop();
            }
        } else if (!flywheelPresetActive) {
            robot.flywheel.stop();
        }

        joined.addData("Test Flywheel Preset A", flywheelPresetActive);
        joined.addData("Test Flywheel Target (tps)", String.format(Locale.US, "%.1f", robot.flywheel.getTargetVelocity()));
        joined.addData("Test Flywheel L/R (tps)", String.format(
                Locale.US,
                "L=%.1f | R=%.1f",
                robot.flywheel.getLeftVelocity(),
                robot.flywheel.getRightVelocity()
        ));
    }

    private void handleTurretTest(double rightX, Telemetry joined) {
        if (Math.abs(rightX) > 0.0) {
            robot.turret.setManualPower(rightX);
        } else if (robot.turret.getControlMode() == TurretSubsystem.ControlMode.MANUAL) {
            robot.turret.setManualPower(0.0);
        }

        joined.addData("TURRET_ZERO_VOLTAGE Candidate (V)", String.format(Locale.US, "%.4f", robot.turret.getRawAnalogVoltage()));
        joined.addData("Test Turret Wrapped (rad / deg)", String.format(
                Locale.US,
                "%.3f rad (%.1f deg)",
                robot.turret.getAngleRad(),
                robot.turret.getAngleDeg()
        ));
        joined.addData("Test Turret Unwrapped (rad)", String.format(Locale.US, "%.3f rad", robot.turret.getUnwrappedAngleRad()));
    }

    private void handleVisionTest(Telemetry joined) {
        joined.addData("Vision Active Pipeline", robot.vision.getPipelineMode().name());

        HiveDetection bestPiece = robot.vision.getBestGamePiece();
        if (bestPiece != null) {
            joined.addData("Test Best Detection", String.format(
                    Locale.US,
                    "%s conf=%.2f tx=%.1f deg dist=%.1f in",
                    bestPiece.type.name(),
                    bestPiece.confidence,
                    bestPiece.txDeg,
                    bestPiece.groundDistanceInches
            ));
        } else {
            joined.addData("Test Best Detection", "NONE (count=" + robot.vision.getDetections().size() + ")");
        }

        HiveTagRules.HiveCellTarget bestHive = robot.vision.getBestHiveTarget();
        if (bestHive != null) {
            joined.addData("Test Scorable Hive Cell", String.format(
                    Locale.US,
                    "Tag %d [%s] tx=%.1f deg range=%.1f in",
                    bestHive.tagId,
                    bestHive.getClusterName(),
                    bestHive.txDeg,
                    bestHive.rangeInches
            ));
        } else {
            joined.addData("Test Scorable Hive Cell", "NONE (" + robot.vision.getHiveStatusReason() + ")");
        }
        joined.addData("Test Nearest Hive Tipped", robot.vision.isNearestHiveTipped());
    }

    private String formatModeHeader(TestMode mode) {
        return String.format(Locale.US, "[%d/%d] %s", modeIndex + 1, modes.length, mode.name());
    }

    private static double applyDeadband(double value, double deadband) {
        if (!Double.isFinite(value) || Math.abs(value) < deadband) {
            return 0.0;
        }
        return value;
    }
}
