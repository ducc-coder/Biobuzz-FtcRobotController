package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Subsystem;

import java.util.Locale;

/**
 * Dual-motor flywheel shooter subsystem (2 REV {@link DcMotorEx} motors).
 *
 * <h3>Mechanism Overview</h3>
 * <ul>
 *   <li>Drives left and right flywheel motors ({@link RobotConstants#FLYWHEEL_LEFT_MOTOR_NAME} and
 *       {@link RobotConstants#FLYWHEEL_RIGHT_MOTOR_NAME}) with {@link DcMotor.ZeroPowerBehavior#FLOAT}
 *       so the high-inertia wheels coast down smoothly without shocking gearboxes, belts, or motor shafts.</li>
 *   <li>Supports <b>Closed-Loop Velocity PIDF</b> ({@link RobotConstants#FLYWHEEL_USE_VELOCITY_PID} = {@code true},
 *       using {@link DcMotor.RunMode#RUN_USING_ENCODER} and {@link DcMotorEx#setVelocityPIDFCoefficients})
 *       as well as an <b>Open-Loop Duty-Cycle Fallback</b> ({@link DcMotor.RunMode#RUN_WITHOUT_ENCODER} +
 *       {@link RobotConstants#FLYWHEEL_OPEN_LOOP_POWER}) if encoder cables are unplugged.</li>
 *   <li>Caches applied direction, run mode, PIDF coefficients, and commanded velocity/power so Lynx RS485
 *       writes occur <b>only when values change</b> in FTControl Panels Configurables rather than every loop.</li>
 *   <li>Wraps each motor lookup in its own defensive {@code try/catch} so missing or partially wired shooter
 *       hardware never crashes an OpMode during build-season bench testing.</li>
 * </ul>
 *
 * <h3>Student Setup &amp; Calibration Guide ({@code // CUSTOMIZE:})</h3>
 * <ol>
 *   <li><b>Verify Motor Directions Independently (CRITICAL):</b> If both motors are mechanically coupled to the
 *       same flywheel shaft or launch opposing wheels across a chute, verify they do NOT fight each other!
 *       Unplug one motor or decouple belts first, spin at low speed, and adjust
 *       {@link RobotConstants#FLYWHEEL_LEFT_REVERSED} and {@link RobotConstants#FLYWHEEL_RIGHT_REVERSED}
 *       so positive velocity launches game pieces <b>forward out of the shooter</b> and both encoders read
 *       <b>positive</b> {@code Flywheel Left Vel (tps)} and {@code Flywheel Right Vel (tps)}.</li>
 *   <li><b>Tune Velocity PIDF in FTControl Panels:</b>
 *     <ul>
 *       <li>Temporarily set {@code FLYWHEEL_KP = 0, FLYWHEEL_KI = 0, FLYWHEEL_KD = 0} and command full speed
 *           to measure max free-speed ticks/sec {@code V_max}, then set {@code FLYWHEEL_KF = 32767.0 / V_max}.</li>
 *       <li>Open Panels Graph and plot {@code Flywheel Target (tps)} vs {@code Flywheel Vel (tps)}. Increase
 *           {@code FLYWHEEL_KP} until shot recovery is crisp without sustained oscillation.</li>
 *     </ul>
 *   </li>
 * </ol>
 */
public class FlywheelSubsystem implements Subsystem {

    /** Logical speed preset used to live-refresh setpoints from FTControl Panels Configurables. */
    public enum Preset {
        OFF,
        IDLE,
        NORMAL,
        FAR,
        CUSTOM
    }

    private static final double EPSILON = 1e-6;
    /** Settle time (ns) before reporting ready in open-loop fallback mode (~600 ms). */
    private static final long OPEN_LOOP_SPINUP_DELAY_NS = 600_000_000L;

    private DcMotorEx leftMotor = null;
    private DcMotorEx rightMotor = null;

    private String leftError = null;
    private String rightError = null;

    private Preset preset = Preset.OFF;
    private double targetVelocity = 0.0;
    private double cachedLeftVelocity = 0.0;
    private double cachedRightVelocity = 0.0;

    private boolean appliedLeftReversed = false;
    private boolean appliedRightReversed = true;
    private DcMotor.RunMode appliedRunMode = null;

    private boolean directOpenLoopOverride = false;
    private double directOpenLoopPower = 0.0;

    private double appliedKp = Double.NaN;
    private double appliedKi = Double.NaN;
    private double appliedKd = Double.NaN;
    private double appliedKf = Double.NaN;

    private double lastSentCommand = Double.NaN;
    private boolean lastSentWasZeroStop = false;
    private long openLoopSpinUpStartNs = 0L;

    @Override
    public void init(HardwareMap hardwareMap) {
        leftMotor = null;
        rightMotor = null;
        leftError = null;
        rightError = null;

        preset = Preset.OFF;
        targetVelocity = 0.0;
        cachedLeftVelocity = 0.0;
        cachedRightVelocity = 0.0;
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        appliedKp = Double.NaN;
        appliedKi = Double.NaN;
        appliedKd = Double.NaN;
        appliedKf = Double.NaN;
        lastSentCommand = Double.NaN;
        lastSentWasZeroStop = false;
        openLoopSpinUpStartNs = 0L;

        if (hardwareMap == null) {
            leftError = "HardwareMap is null";
            rightError = "HardwareMap is null";
            appliedRunMode = null;
            return;
        }

        appliedLeftReversed = RobotConstants.FLYWHEEL_LEFT_REVERSED;
        appliedRightReversed = RobotConstants.FLYWHEEL_RIGHT_REVERSED;

        DcMotor.RunMode initialMode = RobotConstants.FLYWHEEL_USE_VELOCITY_PID
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        appliedRunMode = initialMode;

        // CUSTOMIZE: Match FLYWHEEL_LEFT_MOTOR_NAME and FLYWHEEL_LEFT_REVERSED to your left shooter motor + encoder.
        try {
            leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_LEFT_MOTOR_NAME);
            leftMotor.setDirection(appliedLeftReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            // FLOAT is mandatory on high-RPM flywheels so stopping lets momentum coast down safely.
            leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            leftMotor.setMode(initialMode);
            leftMotor.setPower(0.0);
        } catch (Exception e) {
            leftMotor = null;
            leftError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }

        // CUSTOMIZE: Match FLYWHEEL_RIGHT_MOTOR_NAME and FLYWHEEL_RIGHT_REVERSED; verify it spins WITH leftMotor!
        try {
            rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_RIGHT_MOTOR_NAME);
            rightMotor.setDirection(appliedRightReversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            rightMotor.setMode(initialMode);
            rightMotor.setPower(0.0);
        } catch (Exception e) {
            rightMotor = null;
            rightError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
        }

        if (initialMode == DcMotor.RunMode.RUN_USING_ENCODER) {
            syncPidfIfChanged();
        }
        lastSentWasZeroStop = true;
    }

    /**
     * Spins up the flywheel to the standard scoring velocity ({@link RobotConstants#FLYWHEEL_TARGET_TICKS_PER_SEC}).
     */
    public void spinUp() {
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        preset = Preset.NORMAL;
        updateTargetInternal(RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC);
    }

    /**
     * Spins up the flywheel to the long-range scoring velocity ({@link RobotConstants#FLYWHEEL_FAR_TICKS_PER_SEC}).
     */
    public void spinUpFar() {
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        preset = Preset.FAR;
        updateTargetInternal(RobotConstants.FLYWHEEL_FAR_TICKS_PER_SEC);
    }

    /**
     * Spins the flywheel at a warm-idle velocity ({@link RobotConstants#FLYWHEEL_IDLE_TICKS_PER_SEC})
     * between shots to minimize spin-up recovery time.
     */
    public void spinIdle() {
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        preset = Preset.IDLE;
        updateTargetInternal(RobotConstants.FLYWHEEL_IDLE_TICKS_PER_SEC);
    }

    /**
     * Sets an explicit flywheel velocity setpoint in encoder ticks per second.
     * Passing {@code <= 0.0} coasts the flywheel to a stop.
     *
     * @param ticksPerSec desired flywheel velocity in ticks/sec ({@code >= 0})
     */
    public void setTargetVelocity(double ticksPerSec) {
        if (!Double.isFinite(ticksPerSec) || ticksPerSec <= 0.0) {
            stop();
            return;
        }
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        preset = Preset.CUSTOM;
        updateTargetInternal(ticksPerSec);
    }

    /**
     * Commands a direct open-loop duty-cycle power in {@link DcMotor.RunMode#RUN_WITHOUT_ENCODER}
     * mode, temporarily bypassing velocity PIDF for system identification and auto-tuning.
     * Passing {@code 0.0} (within floating-point epsilon) safely stops and clears the override.
     *
     * @param power desired open-loop power in {@code [-1.0, 1.0]}
     */
    public void setDirectOpenLoopPower(double power) {
        double clamped = clampPower(power);
        if (Math.abs(clamped) <= EPSILON) {
            stop();
            return;
        }
        directOpenLoopOverride = true;
        directOpenLoopPower = clamped;
        preset = Preset.CUSTOM;
        targetVelocity = 0.0;
        openLoopSpinUpStartNs = 0L;
        syncConfigurationIfChanged();
        writeMotorOutputs();
    }

    /**
     * @return {@code true} when direct open-loop duty-cycle override is active
     */
    public boolean isDirectOpenLoopActive() {
        return directOpenLoopOverride;
    }

    /**
     * Sets target velocity to {@code 0.0} and commands {@code 0.0} motor power so the flywheel
     * coasts down smoothly under {@link DcMotor.ZeroPowerBehavior#FLOAT}.
     */
    @Override
    public void stop() {
        directOpenLoopOverride = false;
        directOpenLoopPower = 0.0;
        preset = Preset.OFF;
        targetVelocity = 0.0;
        openLoopSpinUpStartNs = 0L;
        writeMotorOutputs();
    }

    /**
     * @return current target flywheel velocity in encoder ticks per second ({@code 0.0} when stopped)
     */
    public double getTargetVelocity() {
        return targetVelocity;
    }

    /**
     * @return current active speed {@link Preset}
     */
    public Preset getPreset() {
        return preset;
    }

    /**
     * @return latest measured left flywheel velocity in ticks/sec, or {@code 0.0} if absent
     */
    public double getLeftVelocity() {
        return cachedLeftVelocity;
    }

    /**
     * @return latest measured right flywheel velocity in ticks/sec, or {@code 0.0} if absent
     */
    public double getRightVelocity() {
        return cachedRightVelocity;
    }

    /**
     * Returns the average measured velocity across present flywheel motors in ticks/sec.
     * If only one motor is connected during bench testing, returns that motor's velocity.
     *
     * @return average flywheel velocity in ticks/sec, or {@code 0.0} if no motor is present
     */
    public double getAverageVelocity() {
        if (leftMotor != null && rightMotor != null) {
            return 0.5 * (cachedLeftVelocity + cachedRightVelocity);
        } else if (leftMotor != null) {
            return cachedLeftVelocity;
        } else if (rightMotor != null) {
            return cachedRightVelocity;
        }
        return 0.0;
    }

    /**
     * Alias for {@link #isAtTargetVelocity()} indicating the flywheel is running and ready to fire.
     *
     * @return {@code true} when target velocity is positive and the flywheel has reached speed
     */
    public boolean isSpunUp() {
        return isAtTargetVelocity();
    }

    /**
     * Checks whether the flywheel is actively commanded ({@code targetVelocity > 0}) and within
     * {@link RobotConstants#FLYWHEEL_VELOCITY_TOLERANCE} ticks/sec of the target (in velocity PIDF mode),
     * or has completed its spin-up settle window (in open-loop fallback mode).
     *
     * @return {@code true} if ready to launch game pieces
     */
    public boolean isAtTargetVelocity() {
        if (targetVelocity <= 0.0 || (leftMotor == null && rightMotor == null)) {
            return false;
        }
        if (RobotConstants.FLYWHEEL_USE_VELOCITY_PID) {
            double tolerance = Math.max(0.0, RobotConstants.FLYWHEEL_VELOCITY_TOLERANCE);
            return Math.abs(getAverageVelocity() - targetVelocity) <= tolerance;
        } else {
            return openLoopSpinUpStartNs != 0L
                    && (System.nanoTime() - openLoopSpinUpStartNs) >= OPEN_LOOP_SPINUP_DELAY_NS;
        }
    }

    /**
     * @return {@code true} if the left flywheel motor was found in the {@link HardwareMap}
     */
    public boolean isLeftMotorPresent() {
        return leftMotor != null;
    }

    /**
     * @return {@code true} if the right flywheel motor was found in the {@link HardwareMap}
     */
    public boolean isRightMotorPresent() {
        return rightMotor != null;
    }

    /**
     * @return {@code true} when both left and right flywheel {@link DcMotorEx} devices are present
     */
    @Override
    public boolean isHardwarePresent() {
        return leftMotor != null && rightMotor != null;
    }

    @Override
    public void periodic() {
        syncConfigurationIfChanged();

        // Live-refresh active preset velocity if edited on the FTControl Panels dashboard.
        if (preset == Preset.NORMAL) {
            updateTargetInternal(RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC);
        } else if (preset == Preset.FAR) {
            updateTargetInternal(RobotConstants.FLYWHEEL_FAR_TICKS_PER_SEC);
        } else if (preset == Preset.IDLE) {
            updateTargetInternal(RobotConstants.FLYWHEEL_IDLE_TICKS_PER_SEC);
        } else {
            writeMotorOutputs();
        }

        // Read encoder velocities once per loop to minimize Lynx bus reads.
        cachedLeftVelocity = readVelocitySafely(leftMotor);
        cachedRightVelocity = readVelocitySafely(rightMotor);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }
        if (isHardwarePresent()) {
            telemetry.addData("Flywheel Hardware", "OK");
        } else {
            StringBuilder missing = new StringBuilder("MISSING (");
            if (leftMotor == null) {
                missing.append(RobotConstants.FLYWHEEL_LEFT_MOTOR_NAME);
                if (rightMotor == null) {
                    missing.append(", ");
                }
            }
            if (rightMotor == null) {
                missing.append(RobotConstants.FLYWHEEL_RIGHT_MOTOR_NAME);
            }
            missing.append(")");
            telemetry.addData("Flywheel Hardware", missing.toString());
            if (leftError != null) {
                telemetry.addData("Flywheel Left Warning", leftError);
            }
            if (rightError != null) {
                telemetry.addData("Flywheel Right Warning", rightError);
            }
        }

        double avgVel = getAverageVelocity();
        double error = targetVelocity - avgVel;

        String modeLabel = directOpenLoopOverride
                ? "DIRECT_OPEN_LOOP"
                : (RobotConstants.FLYWHEEL_USE_VELOCITY_PID ? "VELOCITY_PIDF" : "OPEN_LOOP");
        telemetry.addData("Flywheel Mode", modeLabel);
        telemetry.addData("Flywheel Target (tps)", String.format(Locale.US, "%.2f", targetVelocity));
        telemetry.addData("Flywheel Vel (tps)", String.format(Locale.US, "%.2f", avgVel));
        telemetry.addData("Flywheel Left Vel (tps)", String.format(Locale.US, "%.2f", cachedLeftVelocity));
        telemetry.addData("Flywheel Right Vel (tps)", String.format(Locale.US, "%.2f", cachedRightVelocity));
        telemetry.addData("Flywheel Error (tps)", String.format(Locale.US, "%.2f", error));
        telemetry.addData("Flywheel Ready", isAtTargetVelocity());
    }

    private void updateTargetInternal(double requestedTicksPerSec) {
        double sanitized = (!Double.isFinite(requestedTicksPerSec) || requestedTicksPerSec <= 0.0)
                ? 0.0
                : requestedTicksPerSec;

        if (sanitized > 0.0 && targetVelocity <= 0.0) {
            openLoopSpinUpStartNs = System.nanoTime();
        } else if (sanitized <= 0.0) {
            openLoopSpinUpStartNs = 0L;
        }

        this.targetVelocity = sanitized;
        syncConfigurationIfChanged();
        writeMotorOutputs();
    }

    private void syncConfigurationIfChanged() {
        if (RobotConstants.FLYWHEEL_LEFT_REVERSED != appliedLeftReversed) {
            appliedLeftReversed = RobotConstants.FLYWHEEL_LEFT_REVERSED;
            if (leftMotor != null) {
                try {
                    leftMotor.setDirection(appliedLeftReversed
                            ? DcMotorSimple.Direction.REVERSE
                            : DcMotorSimple.Direction.FORWARD);
                } catch (Exception ignored) {
                }
            }
            invalidateCommandCache();
        }

        if (RobotConstants.FLYWHEEL_RIGHT_REVERSED != appliedRightReversed) {
            appliedRightReversed = RobotConstants.FLYWHEEL_RIGHT_REVERSED;
            if (rightMotor != null) {
                try {
                    rightMotor.setDirection(appliedRightReversed
                            ? DcMotorSimple.Direction.REVERSE
                            : DcMotorSimple.Direction.FORWARD);
                } catch (Exception ignored) {
                }
            }
            invalidateCommandCache();
        }

        DcMotor.RunMode desiredMode = (!directOpenLoopOverride && RobotConstants.FLYWHEEL_USE_VELOCITY_PID)
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;

        if (desiredMode != appliedRunMode) {
            appliedRunMode = desiredMode;
            if (leftMotor != null) {
                try {
                    leftMotor.setMode(desiredMode);
                } catch (Exception ignored) {
                }
            }
            if (rightMotor != null) {
                try {
                    rightMotor.setMode(desiredMode);
                } catch (Exception ignored) {
                }
            }
            if (desiredMode == DcMotor.RunMode.RUN_USING_ENCODER) {
                // Force PIDF write when switching into closed-loop mode.
                appliedKp = Double.NaN;
            } else if (!directOpenLoopOverride && targetVelocity > 0.0 && openLoopSpinUpStartNs == 0L) {
                openLoopSpinUpStartNs = System.nanoTime();
            }
            invalidateCommandCache();
        }

        if (desiredMode == DcMotor.RunMode.RUN_USING_ENCODER) {
            syncPidfIfChanged();
        }
    }

    private void syncPidfIfChanged() {
        double kp = sanitizeFinite(RobotConstants.FLYWHEEL_KP, 0.0);
        double ki = sanitizeFinite(RobotConstants.FLYWHEEL_KI, 0.0);
        double kd = sanitizeFinite(RobotConstants.FLYWHEEL_KD, 0.0);
        double kf = sanitizeFinite(RobotConstants.FLYWHEEL_KF, 0.0);

        boolean changed = Double.isNaN(appliedKp)
                || Math.abs(kp - appliedKp) > EPSILON
                || Math.abs(ki - appliedKi) > EPSILON
                || Math.abs(kd - appliedKd) > EPSILON
                || Math.abs(kf - appliedKf) > EPSILON;

        if (!changed) {
            return;
        }

        appliedKp = kp;
        appliedKi = ki;
        appliedKd = kd;
        appliedKf = kf;

        if (leftMotor != null) {
            try {
                leftMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
            } catch (Exception ignored) {
            }
        }
        if (rightMotor != null) {
            try {
                rightMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
            } catch (Exception ignored) {
            }
        }
        invalidateCommandCache();
    }

    private void writeMotorOutputs() {
        if (leftMotor == null && rightMotor == null) {
            return;
        }

        if (directOpenLoopOverride) {
            if (lastSentWasZeroStop || Double.isNaN(lastSentCommand)
                    || Math.abs(directOpenLoopPower - lastSentCommand) > EPSILON) {
                setPowerBothSafely(directOpenLoopPower);
                lastSentCommand = directOpenLoopPower;
                lastSentWasZeroStop = false;
            }
            return;
        }

        // When stopped (targetVelocity <= 0), always command setPower(0.0) so REV Hub engages FLOAT coasting
        // rather than actively braking down to 0 ticks/sec via closed-loop PID.
        if (targetVelocity <= 0.0) {
            if (!lastSentWasZeroStop) {
                setPowerBothSafely(0.0);
                lastSentWasZeroStop = true;
                lastSentCommand = 0.0;
            }
            return;
        }

        if (appliedRunMode == DcMotor.RunMode.RUN_USING_ENCODER) {
            if (lastSentWasZeroStop || Double.isNaN(lastSentCommand)
                    || Math.abs(targetVelocity - lastSentCommand) > EPSILON) {
                setVelocityBothSafely(targetVelocity);
                lastSentCommand = targetVelocity;
                lastSentWasZeroStop = false;
            }
        } else {
            double openLoopPower = computeOpenLoopPower(targetVelocity);
            if (lastSentWasZeroStop || Double.isNaN(lastSentCommand)
                    || Math.abs(openLoopPower - lastSentCommand) > EPSILON) {
                setPowerBothSafely(openLoopPower);
                lastSentCommand = openLoopPower;
                lastSentWasZeroStop = false;
            }
        }
    }

    private static double computeOpenLoopPower(double desiredTicksPerSec) {
        double basePower = clampPower(RobotConstants.FLYWHEEL_OPEN_LOOP_POWER);
        double referenceTps = RobotConstants.FLYWHEEL_TARGET_TICKS_PER_SEC;
        if (Double.isFinite(referenceTps) && referenceTps > EPSILON) {
            return clampPower(basePower * (desiredTicksPerSec / referenceTps));
        }
        return basePower;
    }

    private void setPowerBothSafely(double power) {
        if (leftMotor != null) {
            try {
                leftMotor.setPower(power);
            } catch (Exception ignored) {
            }
        }
        if (rightMotor != null) {
            try {
                rightMotor.setPower(power);
            } catch (Exception ignored) {
            }
        }
    }

    private void setVelocityBothSafely(double ticksPerSec) {
        if (leftMotor != null) {
            try {
                leftMotor.setVelocity(ticksPerSec);
            } catch (Exception ignored) {
            }
        }
        if (rightMotor != null) {
            try {
                rightMotor.setVelocity(ticksPerSec);
            } catch (Exception ignored) {
            }
        }
    }

    private static double readVelocitySafely(DcMotorEx motor) {
        if (motor == null) {
            return 0.0;
        }
        try {
            double vel = motor.getVelocity();
            return Double.isFinite(vel) ? vel : 0.0;
        } catch (Exception e) {
            return 0.0;
        }
    }

    private void invalidateCommandCache() {
        lastSentCommand = Double.NaN;
        lastSentWasZeroStop = false;
    }

    private static double sanitizeFinite(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double clampPower(double power) {
        if (!Double.isFinite(power)) {
            return 0.0;
        }
        return Math.max(-1.0, Math.min(1.0, power));
    }
}
