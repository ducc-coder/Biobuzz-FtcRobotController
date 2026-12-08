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
import org.firstinspires.ftc.teamcode.tuning.AutoPidTunerSettings;
import org.firstinspires.ftc.teamcode.tuning.FlywheelAutoTuner;
import org.firstinspires.ftc.teamcode.tuning.TurretAutoTuner;

import java.util.Locale;

/**
 * Automated closed-loop PIDF / PD+kS tuning utility OpMode powered by <b>NextFTC v2</b>
 * ({@link NextOpMode}, {@link BulkReadHook}, {@link CommandGamepad}) and <b>FTControl Panels 1.0.20</b>
 * for both the dual-motor <b>Flywheel</b> ({@link FlywheelAutoTuner}) and the
 * <b>70T:110T Infinite Turret</b> ({@link TurretAutoTuner}).
 *
 * <h3>Controls (Gamepad 1 / Panels Virtual Gamepad 1)</h3>
 * <ul>
 *   <li><b>D-Pad Left / Right</b>: Switch mode between {@code FLYWHEEL_PIDF} and {@code TURRET_PD_KS}</li>
 *   <li><b>Hold A</b> (when {@code REQUIRE_DEADMAN_HOLD = true}): Start and run auto-tune
 *       (releasing {@code A} immediately stops actuators and restores prior {@code RobotConstants})</li>
 *   <li><b>B</b>: Immediate emergency stop and abort</li>
 *   <li><b>X</b> (when {@code COMPLETE}): Apply tuned gains into live {@link RobotConstants}</li>
 *   <li><b>Back</b> (when {@code COMPLETE}): Revert {@link RobotConstants} back to pre-tune backup</li>
 *   <li><b>Hold Y</b> (when idle/complete): Run live step verification test for FTControl Panels Graph</li>
 * </ul>
 */
@NextTeleop(name = "Auto PIDF Tuner", group = "Test")
public class AutoPidTunerOpMode extends NextOpMode {

    public enum TunerMode {
        FLYWHEEL_PIDF,
        TURRET_PD_KS
    }

    private static final double NANOS_PER_SECOND = 1_000_000_000.0;
    private static final double VERIFY_STEP_PERIOD_SEC = 2.5;

    private final Robot robot;
    private final FlywheelAutoTuner flywheelTuner = new FlywheelAutoTuner();
    private final TurretAutoTuner turretTuner = new TurretAutoTuner();
    private final Gamepad combinedGamepad1 = new Gamepad();

    private TunerMode activeMode = TunerMode.FLYWHEEL_PIDF;

    private boolean prevInitDpadLeft = false;
    private boolean prevInitDpadRight = false;
    private boolean requireAReleaseBeforeRestart = false;

    // Pre-tune RobotConstants backups
    private boolean hasFlywheelBackup = false;
    private double backupFlywheelKp = 0.0;
    private double backupFlywheelKi = 0.0;
    private double backupFlywheelKd = 0.0;
    private double backupFlywheelKf = 0.0;
    private boolean backupFlywheelUsePid = true;
    private boolean flywheelAppliedLive = false;

    private boolean hasTurretBackup = false;
    private double backupTurretKp = 0.0;
    private double backupTurretKd = 0.0;
    private double backupTurretKs = 0.0;
    private double backupTurretMaxPower = 0.85;
    private boolean turretAppliedLive = false;
    private boolean turretMaxPowerOverridden = false;

    // Live Y verification step test state
    private boolean verifyStepActive = false;
    private long verifyStartNs = 0L;
    private double verifyOriginWrappedRad = 0.0;
    private double verifyMaxPowerBackup = 0.85;
    private boolean verifySavedTurretMaxPower = false;
    private double latestProgressPct = 0.0;

    public AutoPidTunerOpMode(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        robot.initTeleOp(hardwareMap, telemetry);
        flywheelTuner.reset();
        turretTuner.reset();
    }

    @Override
    public void disabledPeriodic() {
        syncCombinedGamepad();

        if ((combinedGamepad1.dpad_right && !prevInitDpadRight)
                || (combinedGamepad1.dpad_left && !prevInitDpadLeft)) {
            toggleMode();
        }
        prevInitDpadLeft = combinedGamepad1.dpad_left;
        prevInitDpadRight = combinedGamepad1.dpad_right;

        Telemetry joined = robot.getDashboard().getTelemetry();
        joined.addData("Tuner Mode (D-Pad L/R)", activeMode.name());
        joined.addData("Deadman Hold A Required", AutoPidTunerSettings.REQUIRE_DEADMAN_HOLD);
        joined.addData("Status", "INIT (NextFTC v2) - Press PLAY, then hold A to auto-tune");
        robot.update();
    }

    @Override
    public void start() {
        syncCombinedGamepad();
        requireAReleaseBeforeRestart = combinedGamepad1.a;
        verifyStepActive = false;
        latestProgressPct = 0.0;

        CommandGamepad gp1 = new CommandGamepad(combinedGamepad1);

        // Mode switch (D-Pad Left/Right)
        gp1.dpadRight().or(gp1.dpadLeft()).onTrue(Commands.instant(() -> {
            abortActiveRunsAndRestore("Switched tuner mode");
            stopVerifyStepTest();
            toggleMode();
            latestProgressPct = 0.0;
            requireAReleaseBeforeRestart = combinedGamepad1.a;
        }));

        // Emergency stop (B)
        gp1.b().onTrue(Commands.instant(() -> {
            abortActiveRunsAndRestore("Emergency stop (B)");
            stopVerifyStepTest();
            robot.stopAllMechanisms();
            requireAReleaseBeforeRestart = combinedGamepad1.a;
        }));

        // Start auto-tune on rising edge of A (deadman release is checked continuously in periodic())
        gp1.a().onTrue(Commands.instant(() -> {
            if (!isActiveTunerRunning() && !requireAReleaseBeforeRestart) {
                stopVerifyStepTest();
                startActiveTuner(System.nanoTime() / NANOS_PER_SECOND);
            }
        }));

        // Apply tuned gains (X) / Revert to backup (Back) when complete
        gp1.x().onTrue(Commands.instant(() -> {
            if (isActiveTunerRunning()) {
                return;
            }
            if (activeMode == TunerMode.FLYWHEEL_PIDF) {
                FlywheelAutoTuner.Result res = flywheelTuner.getResult();
                if (flywheelTuner.getState() == FlywheelAutoTuner.State.COMPLETE && res != null) {
                    applyFlywheelResult(res);
                }
            } else {
                TurretAutoTuner.Result res = turretTuner.getResult();
                if (turretTuner.getState() == TurretAutoTuner.State.COMPLETE && res != null) {
                    applyTurretResult(res);
                }
            }
        }));

        gp1.back().onTrue(Commands.instant(() -> {
            if (isActiveTunerRunning()) {
                return;
            }
            if (activeMode == TunerMode.FLYWHEEL_PIDF
                    && flywheelTuner.getState() == FlywheelAutoTuner.State.COMPLETE) {
                restoreFlywheelBackup();
            } else if (activeMode == TunerMode.TURRET_PD_KS
                    && turretTuner.getState() == TurretAutoTuner.State.COMPLETE) {
                restoreTurretBackup();
            }
        }));
    }

    @Override
    public void periodic() {
        syncCombinedGamepad();
        double nowSec = System.nanoTime() / NANOS_PER_SECOND;

        if (!combinedGamepad1.a) {
            requireAReleaseBeforeRestart = false;
        }

        // Continuous deadman safety release check while tuning.
        if (isActiveTunerRunning() && AutoPidTunerSettings.REQUIRE_DEADMAN_HOLD && !combinedGamepad1.a) {
            abortActiveRunsAndRestore("Deadman button (A) released");
            robot.stopAllMechanisms();
        }

        // Tick the active tuner state machine if running.
        if (activeMode == TunerMode.FLYWHEEL_PIDF) {
            tickFlywheelTuner(nowSec, combinedGamepad1);
        } else {
            tickTurretTuner(nowSec, combinedGamepad1);
        }

        // Hold Y when not actively auto-tuning to run alternating verification steps for Panels Graph.
        if (!isActiveTunerRunning()) {
            if (combinedGamepad1.y) {
                if (!verifyStepActive) {
                    startVerifyStepTest();
                }
                updateVerifyStepTest(nowSec);
            } else if (verifyStepActive) {
                stopVerifyStepTest();
            }
        }

        publishTelemetry(robot.getDashboard().getTelemetry(), combinedGamepad1);
    }

    @Override
    public void end() {
        abortActiveRunsAndRestore("OpMode stopped");
        stopVerifyStepTest();
        restoreTurretMaxPowerIfOverridden();
        robot.stop();
    }

    private void syncCombinedGamepad() {
        combinedGamepad1.copy(robot.getDashboard().gamepad1(gamepad1));
    }

    private void toggleMode() {
        activeMode = (activeMode == TunerMode.FLYWHEEL_PIDF)
                ? TunerMode.TURRET_PD_KS
                : TunerMode.FLYWHEEL_PIDF;
    }

    private boolean isActiveTunerRunning() {
        return (activeMode == TunerMode.FLYWHEEL_PIDF && flywheelTuner.isRunning())
                || (activeMode == TunerMode.TURRET_PD_KS && turretTuner.isRunning());
    }

    private void startActiveTuner(double nowSec) {
        robot.stopAllMechanisms();
        latestProgressPct = 0.0;
        if (activeMode == TunerMode.FLYWHEEL_PIDF) {
            captureFlywheelBackup();
            flywheelAppliedLive = false;
            flywheelTuner.start(
                    nowSec,
                    AutoPidTunerSettings.buildFlywheelConfig(RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC),
                    robot.flywheel.isLeftMotorPresent(),
                    robot.flywheel.isRightMotorPresent()
            );
        } else {
            captureTurretBackup();
            turretAppliedLive = false;
            turretTuner.start(
                    nowSec,
                    AutoPidTunerSettings.buildTurretConfig(RobotConstants.TURRET_TOLERANCE_RAD),
                    robot.turret.isLeftServoPresent() && robot.turret.isRightServoPresent(),
                    robot.turret.isFeedbackAvailable(),
                    robot.turret.getUnwrappedAngleRad(),
                    robot.turret.getAngleRad()
            );
        }
    }

    private void tickFlywheelTuner(double nowSec, Gamepad g1) {
        if (!flywheelTuner.isRunning()) {
            return;
        }
        FlywheelAutoTuner.Output out = flywheelTuner.update(
                nowSec,
                robot.flywheel.isLeftMotorPresent(),
                robot.flywheel.isRightMotorPresent(),
                robot.flywheel.getLeftVelocity(),
                robot.flywheel.getRightVelocity()
        );
        latestProgressPct = out.progressPct;

        if (out.commandMode == FlywheelAutoTuner.CommandMode.OPEN_LOOP_POWER) {
            robot.flywheel.setDirectOpenLoopPower(out.openLoopPower);
        } else if (out.commandMode == FlywheelAutoTuner.CommandMode.CLOSED_LOOP_VELOCITY) {
            RobotConstants.FLYWHEEL_USE_VELOCITY_PID = true;
            RobotConstants.FLYWHEEL_KP = out.candidateKp;
            RobotConstants.FLYWHEEL_KI = out.candidateKi;
            RobotConstants.FLYWHEEL_KD = out.candidateKd;
            RobotConstants.FLYWHEEL_KF = out.candidateKf;
            robot.flywheel.setTargetVelocity(out.targetVelocityTps);
        } else {
            robot.flywheel.stop();
        }

        if (out.state == FlywheelAutoTuner.State.COMPLETE) {
            robot.flywheel.stop();
            latestProgressPct = 100.0;
            requireAReleaseBeforeRestart = g1.a;
            FlywheelAutoTuner.Result res = flywheelTuner.getResult();
            if (res != null && AutoPidTunerSettings.AUTO_APPLY_ON_COMPLETE) {
                applyFlywheelResult(res);
            } else {
                restoreFlywheelBackup();
            }
        } else if (out.state == FlywheelAutoTuner.State.ABORTED) {
            robot.flywheel.stop();
            latestProgressPct = 0.0;
            requireAReleaseBeforeRestart = g1.a;
            restoreFlywheelBackup();
        }
    }

    private void tickTurretTuner(double nowSec, Gamepad g1) {
        if (!turretTuner.isRunning()) {
            return;
        }
        TurretAutoTuner.Output out = turretTuner.update(
                nowSec,
                robot.turret.getUnwrappedAngleRad(),
                robot.turret.getAngleRad(),
                robot.turret.getVelocityRadPerSec()
        );
        latestProgressPct = out.progressPct;

        if (out.commandMode == TurretAutoTuner.CommandMode.RAW_POWER) {
            turretMaxPowerOverridden = true;
            RobotConstants.TURRET_MAX_POWER = out.powerCap;
            robot.turret.setRawPower(out.rawPower);
        } else if (out.commandMode == TurretAutoTuner.CommandMode.CLOSED_LOOP_TARGET_ANGLE) {
            turretMaxPowerOverridden = true;
            RobotConstants.TURRET_MAX_POWER = out.powerCap;
            RobotConstants.TURRET_KP = out.candidateKp;
            RobotConstants.TURRET_KD = out.candidateKd;
            RobotConstants.TURRET_KS = out.candidateKs;
            robot.turret.setTargetAngleRad(out.targetAngleRad);
        } else {
            robot.turret.stop();
        }

        if (out.state == TurretAutoTuner.State.COMPLETE) {
            robot.turret.stop();
            restoreTurretMaxPowerIfOverridden();
            latestProgressPct = 100.0;
            requireAReleaseBeforeRestart = g1.a;
            TurretAutoTuner.Result res = turretTuner.getResult();
            if (res != null && AutoPidTunerSettings.AUTO_APPLY_ON_COMPLETE) {
                applyTurretResult(res);
            } else {
                restoreTurretBackup();
            }
        } else if (out.state == TurretAutoTuner.State.ABORTED) {
            robot.turret.stop();
            restoreTurretMaxPowerIfOverridden();
            latestProgressPct = 0.0;
            requireAReleaseBeforeRestart = g1.a;
            restoreTurretBackup();
        }
    }

    private void startVerifyStepTest() {
        verifyStepActive = true;
        verifyStartNs = System.nanoTime();
        if (activeMode == TunerMode.TURRET_PD_KS) {
            verifyOriginWrappedRad = robot.turret.getAngleRad();
            verifyMaxPowerBackup = RobotConstants.TURRET_MAX_POWER;
            verifySavedTurretMaxPower = true;
            RobotConstants.TURRET_MAX_POWER = AutoPidTunerSettings.TURRET_MAX_TUNE_POWER;
        }
    }

    private void updateVerifyStepTest(double nowSec) {
        double elapsed = Math.max(0.0, nowSec - (verifyStartNs / NANOS_PER_SECOND));
        int phase = ((int) (elapsed / VERIFY_STEP_PERIOD_SEC)) % 2;

        if (activeMode == TunerMode.FLYWHEEL_PIDF) {
            if (phase == 0) {
                robot.flywheel.spinUp();
            } else {
                robot.flywheel.spinIdle();
            }
        } else {
            double stepRad = Math.toRadians(AutoPidTunerSettings.TURRET_VERIFY_STEP_DEG);
            double target = (phase == 0)
                    ? TurretSubsystem.wrapAngleRad(verifyOriginWrappedRad + stepRad)
                    : verifyOriginWrappedRad;
            robot.turret.setTargetAngleRad(target);
        }
    }

    private void stopVerifyStepTest() {
        if (!verifyStepActive) {
            return;
        }
        verifyStepActive = false;
        if (verifySavedTurretMaxPower) {
            RobotConstants.TURRET_MAX_POWER = verifyMaxPowerBackup;
            verifySavedTurretMaxPower = false;
        }
        robot.stopAllMechanisms();
    }

    private void abortActiveRunsAndRestore(String reason) {
        if (flywheelTuner.isRunning()) {
            flywheelTuner.abort(reason);
            robot.flywheel.stop();
            restoreFlywheelBackup();
            latestProgressPct = 0.0;
        }
        if (turretTuner.isRunning()) {
            turretTuner.abort(reason);
            robot.turret.stop();
            restoreTurretMaxPowerIfOverridden();
            restoreTurretBackup();
            latestProgressPct = 0.0;
        }
    }

    private void captureFlywheelBackup() {
        backupFlywheelKp = RobotConstants.FLYWHEEL_KP;
        backupFlywheelKi = RobotConstants.FLYWHEEL_KI;
        backupFlywheelKd = RobotConstants.FLYWHEEL_KD;
        backupFlywheelKf = RobotConstants.FLYWHEEL_KF;
        backupFlywheelUsePid = RobotConstants.FLYWHEEL_USE_VELOCITY_PID;
        hasFlywheelBackup = true;
    }

    private void restoreFlywheelBackup() {
        if (!hasFlywheelBackup) {
            return;
        }
        RobotConstants.FLYWHEEL_KP = backupFlywheelKp;
        RobotConstants.FLYWHEEL_KI = backupFlywheelKi;
        RobotConstants.FLYWHEEL_KD = backupFlywheelKd;
        RobotConstants.FLYWHEEL_KF = backupFlywheelKf;
        RobotConstants.FLYWHEEL_USE_VELOCITY_PID = backupFlywheelUsePid;
        flywheelAppliedLive = false;
    }

    private void applyFlywheelResult(FlywheelAutoTuner.Result res) {
        RobotConstants.FLYWHEEL_USE_VELOCITY_PID = true;
        RobotConstants.FLYWHEEL_KP = res.kP;
        RobotConstants.FLYWHEEL_KI = res.kI;
        RobotConstants.FLYWHEEL_KD = res.kD;
        RobotConstants.FLYWHEEL_KF = res.kF;
        flywheelAppliedLive = true;
    }

    private void captureTurretBackup() {
        backupTurretKp = RobotConstants.TURRET_KP;
        backupTurretKd = RobotConstants.TURRET_KD;
        backupTurretKs = RobotConstants.TURRET_KS;
        backupTurretMaxPower = RobotConstants.TURRET_MAX_POWER;
        hasTurretBackup = true;
    }

    private void restoreTurretBackup() {
        if (!hasTurretBackup) {
            return;
        }
        RobotConstants.TURRET_KP = backupTurretKp;
        RobotConstants.TURRET_KD = backupTurretKd;
        RobotConstants.TURRET_KS = backupTurretKs;
        RobotConstants.TURRET_MAX_POWER = backupTurretMaxPower;
        turretAppliedLive = false;
    }

    private void restoreTurretMaxPowerIfOverridden() {
        if (turretMaxPowerOverridden && hasTurretBackup) {
            RobotConstants.TURRET_MAX_POWER = backupTurretMaxPower;
        }
        turretMaxPowerOverridden = false;
    }

    private void applyTurretResult(TurretAutoTuner.Result res) {
        RobotConstants.TURRET_KP = res.kP;
        RobotConstants.TURRET_KD = res.kD;
        RobotConstants.TURRET_KS = res.kS;
        if (hasTurretBackup) {
            RobotConstants.TURRET_MAX_POWER = backupTurretMaxPower;
        }
        turretAppliedLive = true;
    }

    private void publishTelemetry(Telemetry joined, Gamepad g1) {
        joined.addData("Tuner Mode (D-Pad L/R)", activeMode.name());
        joined.addData("Verify Step Active (Hold Y)", verifyStepActive);

        if (activeMode == TunerMode.FLYWHEEL_PIDF) {
            double pct = flywheelTuner.isRunning()
                    ? latestProgressPct
                    : (flywheelTuner.getState() == FlywheelAutoTuner.State.COMPLETE ? 100.0 : 0.0);
            joined.addData("Flywheel Tuner State", flywheelTuner.getState().name());
            joined.addData("Flywheel Tuner Status", flywheelTuner.getStatusMessage());
            joined.addData("Flywheel Tune Progress (%)", String.format(Locale.US, "%.1f", pct));
            joined.addData("Applied Live to RobotConstants", flywheelAppliedLive);

            FlywheelAutoTuner.Result res = flywheelTuner.getResult();
            if (res != null) {
                joined.addData("Measured V_max (tps)", String.format(Locale.US, "%.1f", res.measuredVMaxTps));
                joined.addData("Measured Tau (s)", String.format(Locale.US, "%.3f", res.measuredTauSec));
                joined.addData("Best Step Rise (s)", String.format(Locale.US, "%.2f", res.bestRiseTimeSec));
                joined.addData("Best Step Overshoot (%)", String.format(Locale.US, "%.1f", res.bestOvershootPct));
                joined.addData("Best SS Error (tps)", String.format(Locale.US, "%.1f", res.bestSteadyStateErrorTps));
                joined.addData("Left/Right Diff (%)", String.format(Locale.US, "%.1f", res.leftRightSymmetryDiffPct));
                if (res.symmetryWarning) {
                    joined.addData("WARNING Symmetry", "Check flywheel motor balance/encoders!");
                }
                if (res.targetClampedWarning) {
                    joined.addData("NOTE Target Clamped", String.format(Locale.US, "%.0f tps (80%% V_max ceiling)", res.effectiveTargetTps));
                }
                joined.addData("Copy FLYWHEEL_KP", String.format(Locale.US, "%.3f", res.kP));
                joined.addData("Copy FLYWHEEL_KI", String.format(Locale.US, "%.3f", res.kI));
                joined.addData("Copy FLYWHEEL_KD", String.format(Locale.US, "%.3f", res.kD));
                joined.addData("Copy FLYWHEEL_KF", String.format(Locale.US, "%.3f", res.kF));
            }
        } else {
            double pct = turretTuner.isRunning()
                    ? latestProgressPct
                    : (turretTuner.getState() == TurretAutoTuner.State.COMPLETE ? 100.0 : 0.0);
            joined.addData("Turret Tuner State", turretTuner.getState().name());
            joined.addData("Turret Tuner Status", turretTuner.getStatusMessage());
            joined.addData("Turret Tune Progress (%)", String.format(Locale.US, "%.1f", pct));
            joined.addData("Applied Live to RobotConstants", turretAppliedLive);

            TurretAutoTuner.Result res = turretTuner.getResult();
            if (res != null) {
                joined.addData("Relay Ku / Tu (s)", String.format(Locale.US, "%.3f / %.3f", res.relayKu, res.relayTuSec));
                joined.addData("Verify Rise / Settle (s)", String.format(Locale.US, "%.2f / %.2f", res.verifyRiseTimeSec, res.verifySettlingSec));
                joined.addData("Verify Overshoot / Err (deg)", String.format(Locale.US, "%.1f / %.1f", res.verifyOvershootDeg, res.verifyFinalErrorDeg));
                joined.addData("Copy TURRET_KP", String.format(Locale.US, "%.4f", res.kP));
                joined.addData("Copy TURRET_KD", String.format(Locale.US, "%.4f", res.kD));
                joined.addData("Copy TURRET_KS", String.format(Locale.US, "%.4f", res.kS));
                joined.addData("Optional TURRET_VISION_KP", String.format(Locale.US, "%.4f", res.suggestedVisionKp));
            }
        }

        joined.addData("Controls", AutoPidTunerSettings.REQUIRE_DEADMAN_HOLD
                ? "Hold A: Tune | B: E-Stop | X: Apply | Back: Revert | Hold Y: Verify Step | D-Pad L/R: Mode"
                : "A: Start Tune | B: E-Stop | X: Apply | Back: Revert | Hold Y: Verify Step | D-Pad L/R: Mode");
        if (requireAReleaseBeforeRestart && g1.a) {
            joined.addData("Action Needed", "Release A before starting a new tune");
        }
    }
}
